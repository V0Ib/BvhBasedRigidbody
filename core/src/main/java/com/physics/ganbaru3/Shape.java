package com.physics.ganbaru3;

public abstract class Shape {
    abstract public double getArea();
    abstract public double getInertia();
    abstract public AABB getAABB();
    public void refreshPos(Vec2 pos,Complex rotation,Body body){
        this.body=body;
        this.pos=pos;
        this.rotation=rotation;
    }
    Body body;
    Vec2 pos;
    Complex rotation;

}

class CircleShape extends Shape{
    final double radius;
    CircleShape(double radius){
        this.radius=radius;
    }
    @Override
    public double getArea() {
        return radius*radius*Math.PI;
    }

    @Override
    public double getInertia() {
        return radius*radius*radius*radius*Math.PI/2;
    }

    @Override
    public AABB getAABB() {
        return new AABB(pos.x-radius,pos.y-radius,pos.x+radius,pos.y+radius);
    }
}

class PolygonShape extends Shape{
    Vec2[] vertices;
    Vec2[] normals;
    Vec2[] worldVertices;
    Vec2[] worldNormals;
    int count;
    double area;
    double inertia;
    PolygonShape(Vec2[] vertices){
        this.vertices=vertices;
        refreshVertices();
    }

    @Override
    public void refreshPos(Vec2 pos,Complex rotation,Body body){
        super.refreshPos(pos,rotation,body);
        for ( int i = 0; i < count; i++ ) {
            this.worldVertices[i]=rotation.mulVec2(vertices[i]).add(pos);
            this.worldNormals[i]=rotation.mulVec2(normals[i]);
        }
    }

    public static PolygonShape Rect(double width, double height){
        return new PolygonShape(new Vec2[]{new Vec2(width,height),new Vec2(-width,height),new Vec2(-width,-height),new Vec2(width,-height)});
    }
    public void refreshVertices(){
        count=vertices.length;
        normals=new Vec2[count];
        area=0;
        inertia=0;
        for ( int i = 0; i < count; i++ ) {
            Vec2 vert=vertices[i];
            Vec2 next=vertices[(i+1)%count];
            normals[i]=next.sub(vert).crossWithZ(1).normalize();
            area+=Vec2.cross(vert,next)/2;
            inertia+=((Util.sqr(next.distance()) + Util.sqr(vert.distance()) + Vec2.dot(next,vert)) * Vec2.cross(vert,next)) / 6;
        }
        worldVertices=new Vec2[count];
        worldNormals=new Vec2[count];
    }
    @Override
    public double getArea() {
        return area;
    }

    @Override
    public double getInertia() {
        return inertia;
    }

    @Override
    public AABB getAABB() {
        double minX=Double.POSITIVE_INFINITY;
        double minY=Double.POSITIVE_INFINITY;
        double maxX=Double.NEGATIVE_INFINITY;
        double maxY=Double.NEGATIVE_INFINITY;
        for ( Vec2 vertex : worldVertices ){
            minX=Math.min(minX,vertex.x);
            minY=Math.min(minY,vertex.y);
            maxX=Math.max(maxX,vertex.x);
            maxY=Math.max(maxY,vertex.y);
        }
        return new AABB(minX,minY,maxX,maxY);
    }
}
