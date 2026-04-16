package com.physics.ganbaru3;

import java.util.ArrayDeque;
import java.util.List;
import java.util.Queue;

// https://box2d.org/files/ErinCatto_DynamicBVH_GDC2019.pdf
public class BVHTree {
    BVHTree child1;
    BVHTree child2;
    BVHTree parent;
    BVHTreeLeaf leaf;
    AABB aabb;

    @Override
    public String toString() {
        return "{\"id\":\""+Integer.toHexString(this.hashCode())+"\", "+(leaf==null?"\"child1\":"+child1+",\"child2\":"+child2+"}":"\"leaf\":true}");
    }
    public static BVHTree removeElement(BVHTree root, BVHTree leaf){
        if(leaf.parent==null){
            return null;
        }
        BVHTree newRoot=root;
        BVHTree parent=leaf.parent;
        BVHTree sibling=parent.child1==leaf?parent.child2:parent.child1;
        BVHTree grandparent=parent.parent;
        if(grandparent!=null) {
            if(grandparent.child1==parent){
                grandparent.child1=sibling;
            }else{
                grandparent.child2=sibling;
            }
            sibling.parent=grandparent;
        }else{
            newRoot=sibling;
            newRoot.parent=null;
        }
        BVHTree node=grandparent;
        while (node!=null){
            node.aabb=node.child1.aabb.union(node.child2.aabb);
            node=node.parent;
        }
        return newRoot;
    }
    public static BVHTree findBestSibling(BVHTree root, BVHTree leaf){
        if(root==null)
            return null;
        Queue<BVHTree> queue=new ArrayDeque<>();
        queue.add(root);
        double bestCost=Double.POSITIVE_INFINITY;
        BVHTree bestNode=null;
        while(!queue.isEmpty()){
            BVHTree node=queue.remove();
            double unionSurface=node.aabb.unionSurface(leaf.aabb);
            double parentCost=0;
            BVHTree parent=node.parent;
            while (parent!=null){
                parentCost+=parent.aabb.unionCost(leaf.aabb);
                parent=parent.parent;
            }
            double cost=unionSurface+parentCost;
            if(cost<bestCost){
                bestCost=cost;
                bestNode=node;
            }
            if(node.leaf==null ){
                double bestChildCost=parentCost+node.aabb.unionCost(leaf.aabb)+leaf.aabb.surface();
                if(bestChildCost<bestCost){
                    queue.add(node.child1);
                    queue.add(node.child2);
                }
            }
        }
        return bestNode;
    }
    public static BVHTree insertElement(BVHTree root, BVHTree leaf, BVHTree bestNode){
        if(root==null){
            return leaf;
        }
        BVHTree newRoot=root;
        BVHTree node;
        if(bestNode.leaf==null){
            BVHTree newNode=new BVHTree();
            newNode.child1=bestNode.child1;
            newNode.child2=bestNode.child2;
            newNode.child1.parent=newNode;
            newNode.child2.parent=newNode;
            newNode.aabb=bestNode.aabb;
            newNode.parent=bestNode;
            leaf.parent=bestNode;
            bestNode.child1=newNode;
            bestNode.child2=leaf;
            bestNode.aabb=newNode.aabb.union(leaf.aabb);
            node=bestNode;
        }else{
            BVHTree newParent=new BVHTree();
            newParent.child1=bestNode;
            newParent.child2=leaf;
            newParent.parent= bestNode.parent;
            bestNode.parent=newParent;
            leaf.parent=newParent;
            newParent.aabb=newParent.child1.aabb.union(newParent.child2.aabb);
            node=newParent;
            if(newParent.parent!=null){
                if(newParent.parent.child1==bestNode){
                    newParent.parent.child1=newParent;
                }else{
                    newParent.parent.child2=newParent;
                }
            }else{
                newRoot=newParent;
            }
        }
        while (node!=null){
            node.aabb=node.child1.aabb.union(node.child2.aabb);
            node=node.parent;
        }
        return newRoot;
    }
    public static FindSiblingResult findBodySibling(BVHTree root, Body body, PhysicsContext context){
        BVHTree node=new BVHTree();
        node.leaf=new BVHTreeLeaf(body);
        node.aabb=body.getLargerAABB(context);
        body.node=node;
        return new FindSiblingResult(findBestSibling(root,node),node);
    }
    public static BVHTree insertBody(BVHTree root, Body body, PhysicsContext context) {
        FindSiblingResult result=findBodySibling(root,body,context);
        return insertElement(root,result.leafNode,result.sibling);
    }

    public static void collideWith(BVHTree root, AABB aabb, List<Body> list){
        Queue<BVHTree> queue=new ArrayDeque<>();
        queue.add(root);
        while (!queue.isEmpty()){
            BVHTree node=queue.remove();
            if( node.aabb.intersectWithAABB(aabb) ){
                if(node.leaf==null){
                    queue.add(node.child1);
                    queue.add(node.child2);
                }else if(node.leaf.body.aabb.intersectWithAABB(aabb)){
                    list.add(node.leaf.body);
                }
            }
        }
    }
}
class BVHTreeLeaf {
    Body body;

    public BVHTreeLeaf(Body body) {
        this.body = body;
    }
}
class FindSiblingResult{
    BVHTree sibling;
    BVHTree leafNode;

    public FindSiblingResult(BVHTree sibling, BVHTree leafNode) {
        this.sibling = sibling;
        this.leafNode = leafNode;
    }
}
