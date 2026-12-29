package bfs;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;

/** One independent model. All calls are synchronous. Close with try-with-resources. */
public final class Engine implements AutoCloseable {
    static {
        System.loadLibrary("bfs_jni");
        if (version() != 1) throw new LinkageError("Unsupported BFS ABI");
    }
    private long handle = create();
    public static native int version();
    private static native long create();
    private static native void destroy(long id);
    private static native int input(long id, byte[] data, int expected);
    private static native void simulate(long id, int steps);
    private static native int meshData(long id, ByteBuffer target);
    private static native byte[] output(long id, boolean save, int w, int h,
                                        int yaw, int pitch, boolean perspective);

    public synchronized int load(byte[] json) {
        return input(handle, java.util.Objects.requireNonNull(json), -1);
    }
    public synchronized int apply(int revision, String changes) {
        if (revision < 1) throw new IllegalArgumentException("Expected positive revision");
        return input(handle, changes.getBytes(StandardCharsets.UTF_8), revision);
    }
    private static native byte[] solveBytes(long id, byte[] input, int expected);
    public synchronized String solve(int revision, String constraints) {
        return new String(solveBytes(handle, constraints.getBytes(StandardCharsets.UTF_8),
                                     revision), StandardCharsets.UTF_8);
    }
    private static native void setPairs(long id, byte[] pairs);
    private static native byte[] contactBytes(long id);
    public synchronized void setContacts(String pairs) {
        setPairs(handle, pairs.getBytes(StandardCharsets.UTF_8));
    }
    public synchronized String contacts() {
        return new String(contactBytes(handle), StandardCharsets.UTF_8);
    }
    public synchronized void step(int ticks) {
        if (ticks < 1) throw new IllegalArgumentException("Expected positive step count");
        simulate(handle, ticks);
    }
    public synchronized void reset() { simulate(handle, 0); }
    public synchronized int meshSize() { return meshData(handle, null); }
    public synchronized ByteBuffer mesh() {
        return meshInto(ByteBuffer.allocateDirect(meshSize()));
    }
    public synchronized ByteBuffer meshInto(ByteBuffer target) {
        if (!target.isDirect() || target.isReadOnly())
            throw new IllegalArgumentException("Writable direct buffer required");
        int size = meshData(handle, target);
        return target.clear().limit(size).order(ByteOrder.nativeOrder());
    }
    public synchronized byte[] save() { return output(handle,true,0,0,0,0,false); }
    public synchronized byte[] render(int width,int height,int yaw,int pitch,boolean perspective) {
        return output(handle,false,width,height,yaw,pitch,perspective);
    }
    @Override public synchronized void close() {
        if (handle != 0) { destroy(handle); handle = 0; }
    }
}
