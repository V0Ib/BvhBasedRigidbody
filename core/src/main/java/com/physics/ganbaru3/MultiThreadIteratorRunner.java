package com.physics.ganbaru3;

import java.util.List;
import java.util.concurrent.ExecutionException;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Future;
import java.util.function.BiConsumer;
import java.util.function.BiFunction;
import java.util.function.Function;

public abstract class MultiThreadIteratorRunner{
    public static <T> void runMultithreading(int threads,List<T> list,BiFunction<Integer, Integer, Future<?>> runnable){
        Future<?>[] results=new Future<?>[threads];
        for ( int i = 0; i < threads; i++ ) {
            int start=list.size()/threads*i;
            int end=i==threads-1?list.size():list.size()/threads*(i+1);
            results[i]=runnable.apply(start,end);
        }
        for ( Future<?> result : results ){
            try {
                result.get();
            } catch (InterruptedException | ExecutionException e) {
                throw new RuntimeException(e);
            }
        }
    }
    public static <T> void runMultithreading(int threads,T[] array,BiFunction<Integer, Integer, Future<?>> runnable){
        Future<?>[] results=new Future<?>[threads];
        for ( int i = 0; i < threads; i++ ) {
            int start=array.length/threads*i;
            int end=i==threads-1?array.length:array.length/threads*(i+1);
            results[i]=runnable.apply(start,end);
        }
        for ( Future<?> result : results ){
            try {
                result.get();
            } catch (InterruptedException | ExecutionException e) {
                throw new RuntimeException(e);
            }
        }
    }
    public static <T> void runWaitForEach(int threads,List<T> list,Function<Integer, Future<?>> function1,Runnable function2){
        Future<?>[] results=new Future<?>[threads];
        for ( int i = 0; i < list.size() / threads+(list.size()%threads>0?1:0); i++ ) {
            for ( int j = 0; j < threads; j++ ) {
                int start=i*threads+j;
                if(start<list.size())
                    results[j]=function1.apply(start);
            }
            for ( Future<?> result : results ){
                try {
                    if(result!=null)
                        result.get();
                } catch (InterruptedException | ExecutionException e) {
                    throw new RuntimeException(e);
                }
            }
            function2.run();
        }
    }
}
