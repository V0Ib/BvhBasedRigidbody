package com.physics.ganbaru3;

public class AABB {
    double minX;
    double minY;
    double maxX;
    double maxY;
    public AABB(double minX, double minY, double maxX, double maxY) {
        this.minX = minX;
        this.minY = minY;
        this.maxX = maxX;
        this.maxY = maxY;
    }

    public AABB(AABB aabb) {
        this.minX=aabb.minX;
        this.minY=aabb.minY;
        this.maxX=aabb.maxX;
        this.maxY=aabb.maxY;
    }

    public AABB union(AABB aabb){
        return new AABB(Math.min(minX,aabb.minX),Math.min(minY,aabb.minY),Math.max(maxX,aabb.maxX),Math.max(maxY,aabb.maxY));
    }
    public void unionMut(AABB aabb){
        minX=Math.min(minX,aabb.minX);
        minY=Math.min(minY,aabb.minY);
        maxX=Math.max(maxX,aabb.maxX);
        maxY=Math.max(maxY,aabb.maxY);
    }
    public double width(){
        return maxX-minX;
    }
    public double height(){
        return maxY-minY;
    }
    public double surface(){
        return width()*2+height()*2;
    }
    public double unionCost(AABB aabb){
        return unionSurface(aabb)-surface();
    }

    @Override
    public String toString() {
        return "AABB{"+ minX +
            ", " + minY +
            "-> " + maxX +
            ", " + maxY +
            '}';
    }

    public double unionSurface(AABB aabb){
        double minX2=Math.min(minX,aabb.minX);
        double minY2=Math.min(minY,aabb.minY);
        double maxX2=Math.max(maxX,aabb.maxX);
        double maxY2=Math.max(maxY,aabb.maxY);
        return ((maxX2-minX2)+(maxY2-minY2))*2;
    }
    public boolean intersectWithAABB(AABB b){
        return b.minX<=maxX&&minX<=b.maxX&&b.minY<=maxY&&minY<=b.maxY;
    }

    public boolean isInsideOf(AABB aabb) {
        return aabb.minX<=minX&&maxX<=aabb.maxX&&aabb.minY<=minY&&maxY<=aabb.maxY;
    }
}
