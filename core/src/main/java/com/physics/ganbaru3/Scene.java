package com.physics.ganbaru3;

public class Scene {
    public static void loadCircleWalls(World world,Vec2 origin){
        world.addBody(new Body(new CircleShape(2000),0).setPos(new Vec2(0,-2160).add(origin)));
        world.addBody(new Body(new CircleShape(2000),0).setPos(new Vec2(-2220,0).add(origin)));
        world.addBody(new Body(new CircleShape(2000),0).setPos(new Vec2(2220,0).add(origin)));
    }
    public static void loadWalls(World world,Vec2 origin){
        world.addBody(new Body(PolygonShape.Rect(2000,100),0).setPos(new Vec2(0,-320).add(origin)));
        world.addBody(new Body(PolygonShape.Rect(100,2000),0).setPos(new Vec2(-400,0).add(origin)));
        world.addBody(new Body(PolygonShape.Rect(100,2000),0).setPos(new Vec2(400,0).add(origin)));
    }
    public static void loadWideWalls(World world,Vec2 origin){
        world.addBody(new Body(PolygonShape.Rect(6000,100),0).setPos(new Vec2(0,-320).add(origin)));
        world.addBody(new Body(PolygonShape.Rect(100,6000),0).setPos(new Vec2(-5400,0).add(origin)));
        world.addBody(new Body(PolygonShape.Rect(100,6000),0).setPos(new Vec2(5400,0).add(origin)));
    }
    public static void loadRect(World world,Vec2 origin){
        world.addBody(new Body(PolygonShape.Rect(50,100),1).setPos(new Vec2(0,0).add(origin)));
    }
    public static void loadWeirdShape(World world,Vec2 origin){
        world.addBody(new Body(new PolygonShape(new Vec2[]{new Vec2(-30,-50),new Vec2(50,-80),new Vec2(50,50),new Vec2(0,100),new Vec2(-50,50)}),1).setPos(new Vec2(0,0).add(origin)));
    }
    public static void loadCubeStack(World world, Vec2 origin) {
        final double size=10;
        final double space=0;
        final int tall=150;
        for ( int i = 0; i < tall; i++ ) {
            int w=tall-i;
            for ( int j = 0; j < w; j++ ) {
                Shape shape= PolygonShape.Rect(size,size);
                world.addBody(new Body(shape,1).setPos(new Vec2((size*2+space)*(j-w/2.0),i*(size*2+space)+size).add(origin)));
            }
        }
    }
    public static void loadVerticalStack(World world, Vec2 origin) {
        final double size=10;
        final double space=0;
        final int tall=20;
        for ( int i = 0; i < tall; i++ ) {
            Shape shape= PolygonShape.Rect(size,size);
            world.addBody(new Body(shape,1).setPos(new Vec2(0,i*(size*2+space)+size).add(origin)));
        }
    }
}
