package com.physics.ganbaru3;

import java.util.ArrayList;
import java.util.List;

public class Body {
    public BVHTree node;
    Vec2 pos=Vec2.Zero();
    Vec2 velocity=Vec2.Zero();
    double direction;
    double angularVelocity;
    double mass;
    double invMass;
    double inertiaMoment;
    double invInertia;
    double density;
    Shape shape;
    double restitution=0.3;
    double friction=0.6;
    long id;
    AABB aabb;
    Transform transform =new Transform();
    List<Collision> collisions=new ArrayList<>();

    public Body( Shape shape,double density) {
        this.density = density;
        this.shape = shape;
        mass=shape.getArea()*density;
        invMass=mass==0?0:1/mass;
        inertiaMoment=shape.getInertia()*density;
        invInertia=inertiaMoment==0?0:1/inertiaMoment;
        shape.refreshPos(pos,transform.rotation,this);
    }
    public Body setPos(Vec2 pos){
        this.pos=pos;
        return this;
    }
    public AABB getLargerAABB(PhysicsContext context){
        AABB aabb=new AABB(this.aabb);
        double times=context.deltaTime*context.largerAABBSteps;
        Vec2 furthest=new Vec2(aabb.minX,aabb.minY);
        double bestDistance=new Vec2(aabb.minX,aabb.minY).sub(pos).distance();
        double newDistance=Math.max(bestDistance,new Vec2(aabb.maxX,aabb.minY).sub(pos).distance());
        if(newDistance>bestDistance){
            bestDistance=newDistance;
            furthest=new Vec2(aabb.maxX,aabb.minY);
        }
        newDistance=Math.max(bestDistance,new Vec2(aabb.maxX,aabb.maxY).sub(pos).distance());
        if(newDistance>bestDistance){
            bestDistance=newDistance;
            furthest=new Vec2(aabb.maxX,aabb.maxY);
        }
        newDistance=Math.max(bestDistance,new Vec2(aabb.minX,aabb.maxY).sub(pos).distance());
        if(newDistance>bestDistance) {
            bestDistance = newDistance;
            furthest = new Vec2(aabb.minX, aabb.maxY);
        }
        double direction=Math.atan2(furthest.y,furthest.x);
        double deltaDirection=angularVelocity*times;
        int axisPassed= (int) (Math.floor(direction+deltaDirection)-Math.floor(direction));
        int axis=0;
        if(direction>=Math.PI){
            if(direction>=Math.PI/2*3){
                axis=3;
            }else{
                axis=2;
            }
        }else if(direction>=Math.PI/2){
            axis=1;
        }
        if(angularVelocity>0)
            axis=(axis+1)%4;
        int sign= (int) Math.signum(axisPassed);
        axisPassed=Math.min(Math.abs(axisPassed),3);
        for ( int i = 0; i <= axisPassed; i++ ) {
            switch (axis){
                case 0:
                    aabb.maxX=pos.x+bestDistance;
                    break;
                case 1:
                    aabb.maxY=pos.y+bestDistance;
                    break;
                case 2:
                    aabb.minX=pos.x-bestDistance;
                    break;
                case 3:
                    aabb.minY=pos.y-bestDistance;
                    break;
            }
            axis=((axis+sign)%4+4)%4;
        }
        if(velocity.x<0){
            aabb.minX+=velocity.x*times;
        }else{
            aabb.maxX+= velocity.x*times;
        }
        if(velocity.y<0){
            aabb.minY+=velocity.y*times;
        }else{
            aabb.maxY+= velocity.y*times;
        }
        double distance=context.gravity.distance()*times*times;
        aabb.minX-=distance+0.1;
        aabb.minY-=distance+0.1;
        aabb.maxX+=distance+0.1;
        aabb.maxY+=distance+0.1;
        return aabb;
    }
    public void applyImpulse(Vec2 impulse, Vec2 relativePos) {
        velocity.addMut(impulse.scale(invMass));
        angularVelocity+=Vec2.cross(relativePos,impulse)*invInertia;
    }
}
