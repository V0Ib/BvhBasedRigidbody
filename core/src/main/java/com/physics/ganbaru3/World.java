package com.physics.ganbaru3;

import java.util.*;
import java.util.concurrent.*;

public class World {
    public BVHTree treeRoot;
    Body[][] bodyGrid;
    int[] bodyGridLength;
    int gridSize=128;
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
        bodyGrid=new Body[gridSize*gridSize][];
        bodyGridLength=new int[gridSize*gridSize];
        for ( int i = 0; i < bodyGrid.length; i++ ) {
            bodyGrid[i]=new Body[2];
        }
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
//        profiler.start("broad phase");
//        double areaSize=32;
//        for ( int i = 0; i < bodyGrid.length; i++ ) {
//            bodyGridLength[i]=0;
//        }
//        MultiThreadIteratorRunner.runMultithreading(threads,bodyGrid,(start,end)-> executor.submit(()->{
//            for ( Body body:bodies ) {
//                int minI= (int) Util.floor(body.aabb.minX/areaSize);
//                int minJ= (int) Util.floor(body.aabb.minY/areaSize);
//                int maxI= (int) Util.floor(body.aabb.maxX/areaSize);
//                int maxJ= (int) Util.floor(body.aabb.maxY/areaSize);
//                for ( int j = minI; j <= maxI; j++ ) {
//                    for ( int k = minJ; k <= maxJ; k++ ) {
//                        int index=Util.mod(k,gridSize)*gridSize+Util.mod(j,gridSize);
//                        if( index<start||end<=index) continue;
//                        int length=bodyGridLength[index]++;
//                        Body[] bodyGridCell=bodyGrid[index];
//                        int bodyGridCellSize=bodyGridCell.length;
//                        if(length>=bodyGridCellSize){
//                            Body[] newCell=new Body[bodyGridCellSize*2];
//                            bodyGrid[index]=newCell;
//                            System.arraycopy(bodyGridCell,0,newCell,0,bodyGridCellSize);
//                            newCell[length]=body;
//                        }else
//                            bodyGridCell[length]=body;
//                    }
//                }
//            }
//        }));
//        ConcurrentLinkedQueue<Collision> collisions1=new ConcurrentLinkedQueue<>();
//        MultiThreadIteratorRunner.runMultithreading(threads,bodyGrid,(start,end)->executor.submit(()->{
//            Set<Long> collidedPair=new HashSet<>();
//            for ( int i = start; i < end; i++ ) {
//                int length=bodyGridLength[i];
//                Body[] bodyGridCell=bodyGrid[i];
//                for ( int j = 0; j < length - 1; j++ ) {
//                    Body a=bodyGridCell[j];
//                    for ( int k = j+1; k < length; k++ ) {
//                        Body b=bodyGridCell[k];
//                        if(a.invMass==0&&b.invMass==0) continue;
//                        long id=a.id|b.id<<32L;
//                        if(collidedPair.contains(id)) continue;
//                        if(!a.aabb.intersectWithAABB(b.aabb)) continue;
//                        collidedPair.add(id);
//                        intersectPairsQueue.add(new Tuple<>(a,b));
////                        Collision collision=Collision.collideBodies(a,b);
////                        if(collision!=null)
////                            collisions1.add(collision);
//                    }
//                }
//            }
//        }));
//        Set<Long> collidedPair=new HashSet<>();
//        List<Tuple<Body,Body>> intersectPair=new ArrayList<>();
//        for ( Tuple<Body,Body> collision:intersectPairsQueue ){
//            long id=collision.a.id|collision.b.id<<32L;
//            if(!collidedPair.contains(id)){
//                intersectPair.add(collision);
//                collidedPair.add(id);
//            }
//        }
//        profiler.end("broad phase");
//        profiler.start("narrow phase");
//        ConcurrentLinkedQueue<Collision> collisionConcurrentLinkedQueue=new ConcurrentLinkedQueue<>();
//        collisions.clear();
//        MultiThreadIteratorRunner.runMultithreading(threads,intersectPair,(start,end)->executor.submit(()->{
//            for ( int i = start; i < end; i++ ) {
//                Tuple<Body,Body> pair=intersectPair.get(i);
//                Collision collision=Collision.collideBodies(pair.a,pair.b);
//                if(collision!=null)
//                    collisionConcurrentLinkedQueue.add(collision);
//            }
//            }));
//        collisions=new ArrayList<>(collisionConcurrentLinkedQueue);
//        profiler.end("narrow phase");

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
//        int size = 1147483647; // 2^31 - 1
//        int[] array = new int[size];
//
//        for (int i = 0; i < size; i++) {
//            array[i] = i;
//        }
//
//        int threads = 1;
//
//        int chunkSize = size / threads;
//
//        multiply(threads,chunkSize,size,array);
//
//        for (int i = 0; i < size; i++) {
//            array[i] = i;
//        }
//
//        multiply(threads,chunkSize,size,array);

    }
    public static void multiply(int threads,int chunkSize,int size,int[] array){
        ExecutorService executor = Executors.newFixedThreadPool(threads);

        long processStart = System.nanoTime();



        for (int t = 0; t < threads; t++) {
            int start = t * chunkSize;
            int end = (t == threads - 1) ? size : start + chunkSize;

            executor.submit(() -> {
                for (int i = start; i < end; i++) {
                    array[i] *= 2;
                }
            });
        }
        executor.shutdown();
        try {
            executor.awaitTermination(Long.MAX_VALUE, TimeUnit.NANOSECONDS);
        } catch (InterruptedException e) {
            throw new RuntimeException(e);
        }
        long processEnd = System.nanoTime();

        double processTimeSec = (processEnd - processStart) / 1_000_000.0;

        System.out.println("Parallel processing time: " + processTimeSec + " ms");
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
