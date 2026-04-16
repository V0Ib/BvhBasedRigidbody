package com.physics.ganbaru3;

import com.badlogic.gdx.Gdx;
import com.badlogic.gdx.graphics.*;
import com.badlogic.gdx.graphics.glutils.ShapeRenderer;

import java.util.*;

public class Renderer {
    public static final Color RED = new Color(255 / 255f, 0, 0, 1f);
    public static final Color BLUE = new Color(0, 51 / 255f, 136 / 255f, 1f);
    public static final Color PURPLE = new Color(51 / 255f, 0, 238 / 255f, 1f);
    public static final Color GREEN = new Color(68 / 255f, 255 / 255f, 68 / 255f, 1f);
    public static final Color BLACK = new Color(0, 0, 0, 1f);
    public ShapeRenderer batch;

    public Renderer(ShapeRenderer batch) {
        Gdx.gl.glLineWidth(1f);
        this.batch = batch;
        batch.setAutoShapeType(true);
    }
    public void drawAll(World world) {
        List<Body> bodies=world.bodies;
        List<Collision> collisions= new ArrayList<>(world.collisions);
        BVHTree tree=world.treeRoot;
        Gdx.gl.glEnable(GL20.GL_BLEND);
        Gdx.gl.glBlendFunc(GL20.GL_SRC_ALPHA, GL20.GL_ONE_MINUS_SRC_ALPHA);

        batch.begin(ShapeRenderer.ShapeType.Filled);
        for (Body body : bodies) {
            Color c = body.invMass == 0 ? BLACK : BLUE;
            batch.setColor(c.r, c.g, c.b, 34/255f);

            if (body.shape instanceof CircleShape) {
                CircleShape circle = (CircleShape) body.shape;
                batch.circle((float)body.pos.x, (float)body.pos.y, (float)circle.radius);
            } else if (body.shape instanceof PolygonShape) {
                drawFilledPolygon(body, (PolygonShape) body.shape);
            }
        }
        batch.end();
        Gdx.gl.glDisable(GL20.GL_BLEND);

        batch.begin(ShapeRenderer.ShapeType.Line);
        for (Body body : bodies) {
            Color c = body.invMass == 0 ? BLACK : BLUE;
            batch.setColor(c);

            if (body.shape instanceof CircleShape) {
                CircleShape circle = (CircleShape) body.shape;
                batch.circle((float)body.pos.x, (float)body.pos.y, (float)circle.radius);
                Vec2 edgePos = body.pos.add(body.transform.rotation.mulVec2(new Vec2(circle.radius, 0)));
                batch.line((float)body.pos.x, (float)body.pos.y, (float)edgePos.x, (float)edgePos.y);
            } else if (body.shape instanceof PolygonShape) {
                float[] vertices = getVertices(body, (PolygonShape) body.shape);
                batch.polygon(vertices);
            }
        }

        if(false) {
            for ( Collision col : collisions ) {
                for ( Contact con : col.contacts ) {
                    batch.setColor(con.warmStarted ? RED : GREEN);
                    batch.line((float) con.pos.x + 1, (float) con.pos.y,
                        (float) (con.pos.x + col.normal.x * 10 + 1), (float) (con.pos.y + col.normal.y * 10));
                }
            }
        }

        if(tree!=null&&false) {
            Queue<BVHTree> queue = new ArrayDeque<>();
            queue.add(tree);
            while (!queue.isEmpty()) {
                BVHTree node = queue.remove();
                batch.setColor(node.parent==null?RED:BLACK);
                batch.rect((float) node.aabb.minX, (float) node.aabb.minY, (float) node.aabb.width(), (float) node.aabb.height());
                if ( node.leaf == null ) {
                    queue.add(node.child1);
                    queue.add(node.child2);
                }
            }
        }

        batch.end();
    }

    private void drawFilledPolygon(Body a, PolygonShape poly) {
        float x0 = (float) a.transform.move(poly.vertices[0]).x;
        float y0 = (float) a.transform.move(poly.vertices[0]).y;
        for (int i = 1; i < poly.count - 1; i++) {
            Vec2 v1 = a.transform.move(poly.vertices[i]);
            Vec2 v2 = a.transform.move(poly.vertices[i+1]);
            batch.triangle(x0, y0, (float)v1.x, (float)v1.y, (float)v2.x, (float)v2.y);
        }
    }
    public float[] getVertices(Body body,PolygonShape polygonShape){
        float[] vertices=new float[polygonShape.count*2];
        for ( int i = 0; i < polygonShape.count; i++ ) {
            Vec2 v=body.transform.move(polygonShape.vertices[i]);
            vertices[i*2]= (float) v.x;
            vertices[i*2+1]= (float) v.y;
        }
        return vertices;
    }
    public void dispose(){
        batch.dispose();
    }

}
