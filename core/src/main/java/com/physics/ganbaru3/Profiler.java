package com.physics.ganbaru3;

import java.util.Date;
import java.util.HashMap;
import java.util.Map;

public class Profiler {
    Map<String,Long> times;
    Map<String,Long> times2;
    long lastPrintTime=0;
    long timeUntilProfiling=10000+new Date().getTime();

    public Profiler() {
        times=new HashMap<>();
        times2=new HashMap<>();
    }

    public void start(String name){
        long time=new Date().getTime();
        if(time<timeUntilProfiling)
            return;
        times.put(name,time);
    }
    public void end(String name){
        long time=new Date().getTime();
        if(!times.containsKey(name))
            return;
        times2.putIfAbsent(name, 0L);
        times2.put(name,times2.get(name)+time-times.get(name));
        if(time-lastPrintTime>3000){
            lastPrintTime=time;
            log();
        }
    }
    public void log(){
        System.out.println("LOG START");
        long sum=0;
        for ( Map.Entry<String,Long> entry:times2.entrySet() ){
            sum+=entry.getValue();
        }
        for ( Map.Entry<String,Long> entry:times2.entrySet() ){
            System.out.println(entry.getKey()+": "+(entry.getValue()*100.0/sum)+"%");
        }
    }
}
