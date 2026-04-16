package com.physics.ganbaru3;

import com.badlogic.gdx.ApplicationAdapter;
import com.badlogic.gdx.Gdx;
import com.badlogic.gdx.graphics.Camera;
import com.badlogic.gdx.graphics.FPSLogger;
import com.badlogic.gdx.graphics.OrthographicCamera;
import com.badlogic.gdx.graphics.glutils.ShapeRenderer;
import com.badlogic.gdx.utils.ScreenUtils;

import java.util.Date;
import java.util.List;

/** {@link com.badlogic.gdx.ApplicationListener} implementation shared by all platforms. */
public class Main extends ApplicationAdapter {
    private Renderer renderer;
    private ShapeRenderer batch;
    private World world;
    private Camera camera;
    private FPSLogger fpsLogger;

    @Override
    public void create() {
        batch=new ShapeRenderer();
        renderer=new Renderer(batch);
        float windowW = Gdx.graphics.getWidth();
        float windowH = Gdx.graphics.getHeight();
        camera=new OrthographicCamera(windowW,windowH);
        camera.viewportHeight*=8f;
        camera.viewportWidth*=8f;
        world=new World();
        Scene.loadCircleWalls(world,Vec2.Zero());
//        Scene.loadCubeStack(world,new Vec2(0,-220));
        fpsLogger=new FPSLogger();
        world.addBody(new Body(new CircleShape(500),1).setPos(new Vec2(-5000,300))).velocity.x=9000;
        world.addBody(new Body(new CircleShape(500),1).setPos(new Vec2(-5000,1800))).velocity.x=9000;
        long time=new Date().getTime();
        for ( int i = 0; i < 0; i++ ) {
            world.step();
        }
//        world.treeRoot=BVHTreeNode.createTree(world.bodies, world.context);
        world.addBody(new Body(new CircleShape(20),1).setPos((new Vec2(10,-80))));
        System.out.println(new Date().getTime()-time);
        world.create();

    }

    @Override
    public void render() {
        ScreenUtils.clear(1f, 1f, 1f, 1f);
        camera.update();
        batch.setProjectionMatrix(camera.combined);
        world.addBody(new Body(new CircleShape(20),1).setPos((new Vec2(0,-80))));
        world.step();
        System.out.println("bodies:"+world.bodies.size());
        renderer.drawAll(world);
        fpsLogger.log();
    }

    @Override
    public void dispose() {
        renderer.dispose();
        world.dispose();
    }
}
