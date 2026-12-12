package org.firstinspires.ftc.teamcode.subsystems.internal;


import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

public class MultithreadSubsystem {
    private static final int numCores = Runtime.getRuntime().availableProcessors();
    private static ExecutorService executor = null;
    private static int pendingTasks = 0;

    public static synchronized void addProcess(Runnable process) {
        if (executor == null || executor.isShutdown()) { // Executor shut down, need to start again
            executor = Executors.newFixedThreadPool(Math.max(1, numCores - 1));
            pendingTasks = 0;
        }

        pendingTasks++;
        executor.submit(() -> {
            try {
                process.run();
            } finally {
                synchronized (MultithreadSubsystem.class) {
                    pendingTasks--;
                }
            }
        });
    }


    /**
     * Call after adding all tasks to stop accepting new tasks.
     */
    public static synchronized void startShutdown() {
        if (executor != null && !executor.isShutdown()) {
            executor.shutdown();
        }
    }

    /**
     * Check for completion
     */
    public static synchronized boolean isComplete() {
        if (executor == null) return true;
        return executor.isTerminated();
    }
}

