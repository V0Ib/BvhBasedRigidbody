package com.physics.ganbaru3;

import java.util.Map;

public class Collision {
    Body a;
    Body b;
    Vec2 normal;
    Contact[] contacts;

    double restitution;
    double friction;

    public Collision(Body a, Body b, Vec2 normal, Contact[] contacts) {
        this.a = a;
        this.b = b;
        this.normal = normal;
        this.contacts=contacts;
        restitution=Math.max(a.restitution,b.restitution);
        friction=Math.sqrt(a.friction*b.friction);
    }
    public void init(PhysicsContext context){
        for(Contact contact : contacts) {
            contact.relativePosA=contact.pos.sub(a.pos);
            contact.relativePosB=contact.pos.sub(b.pos);
            Vec2 aVel=a.velocity.add(contact.relativePosA.crossZWith(a.angularVelocity));
            Vec2 bVel=b.velocity.add(contact.relativePosB.crossZWith(b.angularVelocity));
            contact.targetVelocity = Math.max(-restitution * Vec2.dot(normal, bVel.subMut(aVel)) - context.minElastic, 0) + contact.penetration * context.biasRate;
            double raDot = Vec2.dot(contact.relativePosA,normal);
            double rbDot = Vec2.dot(contact.relativePosB,normal);
            double raCross = Vec2.cross(contact.relativePosA,normal);
            double rbCross = Vec2.cross(contact.relativePosB,normal);
            contact.invNormalMass = a.invMass + b.invMass + raCross*raCross*a.invInertia+rbCross*rbCross*b.invInertia;
            contact.invTangentMass = a.invMass + b.invMass + raDot*raDot*a.invInertia + rbDot*rbDot*b.invInertia;
            contact.invOtherMass = raDot*raCross*a.invInertia + rbDot*rbCross*b.invInertia;
            contact.warmStarted=false;
        }
    }

    public void warmStart(Collision oldCollision) {
        for(int i=0;i<Math.min(oldCollision.contacts.length,contacts.length);i++){
            Contact oldContact=oldCollision.contacts[i];
            Contact newContact=contacts[i];
            Vec2 normalImpulseVector=normal.scale(oldContact.normalImpulseSum).addMut(normal.crossZWith(oldContact.tangentImpulseSum));
            a.velocity=a.velocity.sub(normalImpulseVector.scale(a.invMass));
            a.angularVelocity -= Vec2.cross(newContact.relativePosA,normalImpulseVector) * a.invInertia;
            b.velocity=b.velocity.add(normalImpulseVector.scale(b.invMass));
            b.angularVelocity += Vec2.cross(newContact.relativePosB,normalImpulseVector) * b.invInertia;

            newContact.normalImpulseSum=oldContact.normalImpulseSum;
            newContact.tangentImpulseSum=oldContact.tangentImpulseSum;
            newContact.warmStarted=true;
        }
    }
    public void solve(PhysicsContext context){
        for(Contact contact : contacts){
            Vec2 aVel = a.velocity.add(contact.relativePosA.crossZWith(a.angularVelocity));
            Vec2 bVel = b.velocity.add(contact.relativePosB.crossZWith(b.angularVelocity));
            Vec2 rv = bVel.subMut(aVel);

            double rvDot = Vec2.dot(normal,rv) - contact.normalImpulseSum * contact.invNormalMass - contact.tangentImpulseSum * contact.invOtherMass;
            double normalVelocity = contact.targetVelocity - rvDot;
            if (normalVelocity < 0) {
                Vec2 impulseVector = normal.scale(-contact.normalImpulseSum).addMut(normal.crossZWith(-contact.tangentImpulseSum));
                a.applyImpulse(impulseVector.reverse(), contact.relativePosA);
                b.applyImpulse(impulseVector, contact.relativePosB);
                contact.normalImpulseSum = 0;
                contact.tangentImpulseSum = 0;
                continue;
            }
            double tangentVelocity = -Vec2.cross(normal,rv) + contact.normalImpulseSum * contact.invOtherMass + contact.tangentImpulseSum * contact.invTangentMass;
            double dampedInvNormalMass = contact.invNormalMass * context.massDamping;
            double tangentImpulse =
                (tangentVelocity * dampedInvNormalMass - normalVelocity * contact.invOtherMass) / (dampedInvNormalMass * contact.invTangentMass - Util.sqr(contact.invOtherMass));
            double normalImpulse = (normalVelocity - tangentImpulse * contact.invOtherMass) / dampedInvNormalMass;

            if (Math.abs(tangentImpulse) > normalImpulse * friction) {
                double sign = Math.signum(tangentVelocity);
                normalImpulse = normalVelocity / (dampedInvNormalMass + contact.invOtherMass * friction * sign);
                tangentImpulse = normalImpulse * friction * sign;
            }

            Vec2 impulseVector = normal.scale(normalImpulse - contact.normalImpulseSum).addMut(normal.crossZWith(tangentImpulse - contact.tangentImpulseSum));
            contact.normalImpulseSum = normalImpulse;
            contact.tangentImpulseSum = tangentImpulse;
            a.applyImpulse(impulseVector.reverse(), contact.relativePosA);
            b.applyImpulse(impulseVector, contact.relativePosB);
        }
    }


    public static Collision collideCircles(CircleShape a, CircleShape b){
        Vec2 rp=b.pos.sub(a.pos);
        double penetration=-rp.distance()+a.radius+b.radius;
        if(penetration<0)
            return null;
        Vec2 normal=rp.normalize();
        return new Collision(a.body,b.body,normal,new Contact[]{new Contact(b.pos.sub(normal.scale(-b.radius)),penetration)});
    }
    public static Collision collideCirclePolygon(CircleShape a, PolygonShape b){
        double minPenetration=Double.POSITIVE_INFINITY;
        int faceIndex=-1;
        for ( int i = 0; i < b.count; i++ ) {
            Vec2 normal=b.worldNormals[i];
            double penetration=Vec2.dot(normal,b.worldVertices[i].sub(a.pos));
            if(penetration<minPenetration){
                minPenetration=penetration;
                faceIndex=i;
            }
        }
        minPenetration+=a.radius;
        if(minPenetration<0)
            return null;
        Vec2 normal=b.worldNormals[faceIndex];
        Vec2 edgeMinVector=b.worldVertices[faceIndex];
        double edgeMin=Vec2.cross(normal,edgeMinVector);
        double edgeMax=Vec2.cross(normal,b.worldVertices[(faceIndex+1)%b.count])-edgeMin;
        double circleProjected=Vec2.cross(normal,a.pos)-edgeMin;
        if(0<circleProjected&&circleProjected<edgeMax){
            return new Collision(b.body,a.body,normal,new Contact[]{new Contact(a.pos.add(normal.scale(-a.radius)),minPenetration)});
        }else {
            double closest=0<circleProjected?edgeMax:0;
            Vec2 closestPoint=normal.crossZWith(closest).add(edgeMinVector);
            Vec2 rp=closestPoint.sub(a.pos);
            double distance=rp.distance();
            if(distance>a.radius)
                return null;
            return new Collision(a.body,b.body,rp.normalize(),new Contact[]{new Contact(closestPoint,a.radius-distance)});
        }
    }
    public static Collision collidePolygons(PolygonShape a, PolygonShape b){
        double[] separationReturn=new double[1];
        int faceA=findMaxSeparation(a,b,separationReturn);
        double separationA=separationReturn[0];
        if(separationA>0) return null;
        int faceB=findMaxSeparation(b,a,separationReturn);
        double separationB=separationReturn[0];
        if(separationB>0) return null;
        int faceIndex;
        PolygonShape facePolygon;
        PolygonShape vertexPolygon;
        if(separationA>separationB){
            faceIndex=faceA;
            facePolygon=a;
            vertexPolygon=b;
        }else{
            faceIndex=faceB;
            facePolygon=b;
            vertexPolygon=a;
        }
        Vec2 normal=facePolygon.worldNormals[faceIndex];
        int face2Index=-1;
        double dotMin=Double.POSITIVE_INFINITY;
        for ( int i = 0; i < vertexPolygon.count; i++ ) {
            Vec2 face2=vertexPolygon.worldNormals[i];
            double dot=Vec2.dot(normal,face2);
            if(dot<dotMin){
                dotMin=dot;
                face2Index=i;
            }
        }
        Vec2 face1=facePolygon.worldVertices[faceIndex];
        Vec2[] points=clipLineToEdge(
            vertexPolygon.worldVertices[(face2Index+1)%vertexPolygon.count],
            vertexPolygon.worldVertices[face2Index],
            face1,
            facePolygon.worldVertices[(faceIndex+1)%facePolygon.count],normal);
        if(points.length==0)
            return null;
        Contact[] contacts=new Contact[points.length];
        for ( int i = 0; i < contacts.length; i++ ) {
            Vec2 point=points[i];
            contacts[i]=new Contact(point,Vec2.dot(normal,face1.sub(point)));
        }
        return new Collision(facePolygon.body,vertexPolygon.body,normal,contacts);
    }
    public static int findMaxSeparation(PolygonShape normalPolygon, PolygonShape vertexPolygon,double[] separationReturn) {
        double maxDistance = Double.NEGATIVE_INFINITY;
        int index = -1;
        for ( int i = 0; i < normalPolygon.count; i++ ) {
            double minDistance = Double.POSITIVE_INFINITY;
            for ( int j = 0; j < vertexPolygon.count; j++ ) {
                double distance = Vec2.dot(normalPolygon.worldNormals[i], vertexPolygon.worldVertices[j].sub(normalPolygon.worldVertices[i]));
                if ( distance < minDistance ) {
                    minDistance = distance;
                }
            }
            if ( minDistance > maxDistance ) {
                maxDistance = minDistance;
                index = i;
                if ( maxDistance > 0 )
                    break;
            }
        }
        separationReturn[0] = maxDistance;
        return index;
    }
    public static Vec2[] clipLineToEdge(Vec2 line1,Vec2 line2,Vec2 edge1,Vec2 edge2,Vec2 normal){
        double lineLower=Vec2.cross(normal,line1);
        double lineUpper=Vec2.cross(normal,line2);
        double edgeLower=Vec2.cross(normal,edge1);
        double edgeUpper=Vec2.cross(normal,edge2);
        Vec2 clipped1;
        if(edgeUpper<lineUpper){
            clipped1=Vec2.lerp((edgeUpper-lineLower)/(lineUpper-lineLower),line1,line2);
        }else{
            clipped1=line2;
        }
        Vec2 clipped2;
        if(lineLower<edgeLower){
            clipped2=Vec2.lerp((edgeLower-lineLower)/(lineUpper-lineLower),line1,line2);
        }else{
            clipped2=line1;
        }
        Vec2[] points;
        if(Vec2.dot(normal,clipped1.sub(edge1))<=0){
            if(Vec2.dot(normal,clipped2.sub(edge1))<=0){
                points=new Vec2[]{clipped1,clipped2};
            }else{
                points=new Vec2[]{clipped1};
            }
        }else{
            if(Vec2.dot(normal,clipped2.sub(edge1))<=0){
                points=new Vec2[]{clipped2};
            }else{
                points=new Vec2[0];
            }
        }
        return points;
    }
    public static Collision collideBodies(Body a, Body b){
        if(a.shape instanceof CircleShape){
            if(b.shape instanceof CircleShape){
                return collideCircles((CircleShape) a.shape,(CircleShape) b.shape);
            }else if(b.shape instanceof PolygonShape){
                return collideCirclePolygon((CircleShape) a.shape,(PolygonShape) b.shape);
            }
        }else if(a.shape instanceof PolygonShape){
            if(b.shape instanceof CircleShape){
                return collideCirclePolygon((CircleShape) b.shape, (PolygonShape) a.shape);
            }else if(b.shape instanceof PolygonShape){
                return collidePolygons((PolygonShape) a.shape,(PolygonShape) b.shape);
            }
        }
        return null;
    }

}
class Contact{
    public boolean warmStarted;
    Vec2 pos;
    double penetration;

    double targetVelocity;
    double invNormalMass;
    double invTangentMass;
    double invOtherMass;

    double normalImpulseSum;
    double tangentImpulseSum;

    Vec2 relativePosA;
    Vec2 relativePosB;

    public Contact(Vec2 pos, double penetration) {
        this.pos = pos;
        this.penetration = penetration;

    }
}
