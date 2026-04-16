package com.physics.ganbaru3;

public class Vec2 {
    public double x;
    public double y;
    Vec2(double x,double y){
        this.x=x;
        this.y=y;
    }
    public static Vec2 Zero(){
        return new Vec2(0,0);
    }
    public static double dot(Vec2 a,Vec2 b){
        return a.x*b.x+a.y*b.y;
    }
    public static double cross(Vec2 a,Vec2 b) {
        return a.x * b.y - a.y * b.x;
    }
    public static Vec2 lerp(double rate,Vec2 a,Vec2 b){
        return a.scale(1-rate).addMut(b.scale(rate));
    }
    public Vec2 add(Vec2 b){
        return new Vec2(this.x+b.x,this.y+b.y);
    }
    public Vec2 sub(Vec2 b){
        return new Vec2(this.x-b.x,this.y-b.y);
    }
    public Vec2 scale(double s) {
        return new Vec2(this.x * s, this.y * s);
    }
    public Vec2 crossWithZ(double b) {
        return new Vec2(this.y * b, -this.x * b);
    }
    public Vec2 crossZWith(double b) {
        return new Vec2(-this.y * b, this.x * b);
    }
    public double distance() {
        return Math.sqrt(this.x * this.x + this.y * this.y);
    }
    public Vec2 normalize() {
        double distance = this.distance();
        return Math.abs(distance) < 0.00000001 ? new Vec2(0, 1) : this.scale(1 / distance);
    }
    public Vec2 reverse() {
        return this.scale(-1);
    }

    public Vec2 addMut(Vec2 b){
        this.x+=b.x;
        this.y+=b.y;
        return this;
    }
    public Vec2 subMut(Vec2 b){
        this.x-=b.x;
        this.y-=b.y;
        return this;
}
    public Vec2 scaleMut(double s) {
        this.x*=s;
        this.y*=s;
        return this;
    }
    public Vec2 crossWithZMut(double b) {
        double x=this.y*b;
        this.y=-this.x*b;
        this.x=x;
        return this;
    }
    public Vec2 crossZWithMut(double b) {
        double x=-this.y*b;
        this.y=this.x*b;
        this.x=x;
        return this;
    }
    public String toString() {
        return "("+this.x+", "+this.y+")";
    }
    public boolean equals(Vec2 b) {
        return b.x == this.x && b.y == this.y;
    }
}
class Complex{
    double a;
    double b;
    public Complex(double a, double b) {
        this.a = a;
        this.b = b;
    }
    public static Complex Unit(){
        return new Complex(1,0);
    }
    public static Complex Rotation(double direction){
        return new Complex(Math.cos(direction),Math.sin(direction));
    }
    public Vec2 mulVec2(Vec2 v){
        return new Vec2(this.a*v.x-this.b*v.y,this.a*v.y+this.b*v.x);
    }
}
class Transform{
    Vec2 pos;
    Complex rotation;

    public Transform(Vec2 pos, Complex rotation) {
        this.pos = pos;
        this.rotation = rotation;
    }
    public Transform() {
        this.pos = Vec2.Zero();
        this.rotation = Complex.Unit();
    }
    public Vec2 move(Vec2 v){
        return rotation.mulVec2(v).add(pos);
    }
    public Vec2 rot(Vec2 v){
        return rotation.mulVec2(v);
    }
}
class Util{
    public static double clamp(double value,double min,double max){
        return Math.max(Math.min(max,value),min);
    }
    public static double sqr(double value){
        return value*value;
    }
    public static double floor(double d){
        return d<0?Math.ceil(d):Math.floor(d);
    }

    public static int mod(int a, int b) {
        return (a%b+b)%b;
    }
}
class Tuple<A,B>{
    A a;
    B b;

    public Tuple(A a, B b) {
        this.a = a;
        this.b = b;
    }
}
