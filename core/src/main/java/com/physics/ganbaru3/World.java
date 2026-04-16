package com.physics.ganbaru3;

import java.util.*;
import java.util.concurrent.*;

public class World {
    public BVHTree treeRoot;
    List<Body> bodies;
    List<Body> bodiesToAdd;
    List<Collision> collisions;
    PhysicsContext context=new PhysicsContext();
    ExecutorService executor;
    Profiler profiler;
    long maxId=0;
    int threads;

    public World() {
        bodies=new ArrayList<>();
        bodiesToAdd=new ArrayList<>();
        collisions =new ArrayList<>();
        threads=12;
        executor= Executors.newFixedThreadPool(threads);
        profiler=new Profiler();
    }
    public void step(){
        profiler.start("integrate");
        MultiThreadIteratorRunner.runMultithreading(threads,bodies,(start,end)->executor.submit(()-> {
                for ( int i = start; i < end; i++ ) {
                    Body body=bodies.get(i);
                    body.pos.addMut(body.velocity.scale(context.deltaTime));
                    body.direction+=body.angularVelocity*context.deltaTime;
                    body.direction=(body.direction%(Math.PI*2)+Math.PI*2)%(Math.PI*2);
                    if ( body.invMass != 0 )
                        body.velocity = body.velocity.add(context.gravity.scale(context.deltaTime));
                    body.transform = new Transform(body.pos, Complex.Rotation(body.direction));
                    body.shape.refreshPos(body.pos, body.transform.rotation, body);
                    body.aabb = body.shape.getAABB();
                }
            }));
        profiler.end("integrate");

        profiler.start("move tree");
        for ( Body body : bodiesToAdd ){
            treeRoot= BVHTree.insertBody(treeRoot,body,context);
        }
        bodiesToAdd.clear();
        List<Body> movedBodies=new ArrayList<>();
        for(Body body : bodies){
            if(!body.aabb.isInsideOf(body.node.aabb)){
                treeRoot= BVHTree.removeElement(treeRoot,body.node);
                movedBodies.add(body);
            }
        }
        ConcurrentLinkedQueue<FindSiblingResult> findSiblingResults=new ConcurrentLinkedQueue<>();
        MultiThreadIteratorRunner.runWaitForEach(threads,movedBodies,(start)->executor.submit(()->{
            findSiblingResults.add(BVHTree.findBodySibling(treeRoot,movedBodies.get(start),context));
        }),()->{
            for ( FindSiblingResult result:findSiblingResults ){
                treeRoot= BVHTree.insertElement(treeRoot,result.leafNode,result.sibling);
            }
            findSiblingResults.clear();
        });
        profiler.end("move tree");

        ConcurrentLinkedQueue<Tuple<Body,Body>> intersectPairsQueue=new ConcurrentLinkedQueue<>();

        profiler.start("broad phase");
        MultiThreadIteratorRunner.runMultithreading(threads,bodies,(start,end)-> executor.submit(()->{
            for ( int i = start; i < end; i++ ) {
                Body a=bodies.get(i);
                if(a.invMass==0)
                    continue;
                List<Body> collided = new ArrayList<>();
                BVHTree.collideWith(treeRoot,a.aabb, collided);
                for ( Body b : collided ) {
                    if(a.id>=b.id&&b.invMass!=0) continue;
                    intersectPairsQueue.add(new Tuple<>(a,b));
                }
            }
        }));
        profiler.end("broad phase");

        profiler.start("narrow phase");
        List<Tuple<Body,Body>> intersectPairs=new ArrayList<>(intersectPairsQueue);
        ConcurrentLinkedQueue<Collision> collisionsQueue=new ConcurrentLinkedQueue<>();
        MultiThreadIteratorRunner.runMultithreading(threads,intersectPairs,(start,end)-> executor.submit(()->{
            for ( int j = start; j < end; j++ ) {
                Tuple<Body,Body> pair=intersectPairs.get(j);
                Collision collision=Collision.collideBodies(pair.a,pair.b);
                if(collision!=null) {
                    collision.init(context);
                    collisionsQueue.add(collision);
                }
            }
        }));
        profiler.end("narrow phase");
        collisions=new ArrayList<>(collisionsQueue);

        profiler.start("solve");

        MultiThreadIteratorRunner.runMultithreading(threads,collisions,(start,end)->executor.submit(()->{
            for ( int j = start; j < end; j++ ) {
                Collision collision=collisions.get(j);
                boolean warmed=false;
                for(Collision oldCollision : collision.a.collisions) {
                    if(oldCollision.b==collision.b) {
                        Body a=collision.a;
                        synchronized (a) {
                            Body b=collision.b;
                            synchronized (b) {
                                collision.warmStart(oldCollision);
                            }
                        }
                        warmed=true;
                        break;
                    }
                }
                if(!warmed) {
                    for ( Collision oldCollision : collision.b.collisions ) {
                        if ( oldCollision.b == collision.a ) {
                            Body a=collision.a;
                            synchronized (a) {
                                Body b=collision.b;
                                synchronized (b) {
                                    collision.warmStart(oldCollision);
                                }
                            }
                            break;
                        }
                    }
                }
            }
        }));
        for ( int i = 0; i < context.iteration; i++ ) {
            MultiThreadIteratorRunner.runMultithreading(threads,collisions,(start,end)->executor.submit(()-> {
                for ( int j = start; j < end; j++ ) {
                    Collision collision = collisions.get(j);
                    Body a=collision.a;
                    synchronized (a) {
                        Body b=collision.b;
                        synchronized (b) {
                            collision.solve(context);
                        }
                    }
                }
            }));
        }
        profiler.end("solve");
        for(Body body:bodies){
            body.collisions.clear();
        }
        for( Collision collision : collisions ){
            collision.a.collisions.add(collision);
        }
    }
    public Body addBody(Body b){
        bodies.add(b);
        bodiesToAdd.add(b);
        b.id=maxId++;
        return b;
    }

    public void dispose() {
        executor.shutdown();
    }

    public void create() {
    }
}
class PhysicsContext{
    public double deltaTime=1.0/60.0;
    public double minElastic=10;
    public int iteration=8;
    public Vec2 gravity=new Vec2(0,-500);
    public double largerAABBSteps=10;
    public double softnessDampingRate=10;
    public double softnessFrequency=25;
    public double massDamping;
    public double biasRate;

    PhysicsContext(){
        refreshSoftness();
    }
    public void refreshSoftness(){
        double omega = 2.0 * Math.PI * softnessFrequency; // angular frequency
        double a1 = 2.0 * softnessDampingRate + omega * this.deltaTime;
        double a2 = this.deltaTime * omega * a1;
        this.massDamping=1.0+1.0/a2;
        this.biasRate=omega/a1;
    }
}
