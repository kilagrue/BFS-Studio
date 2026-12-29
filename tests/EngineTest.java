import bfs.Engine;
import java.nio.*;
import java.nio.file.*;
import java.util.Arrays;
import java.util.concurrent.CompletableFuture;

class EngineTest {
    static void check(boolean ok) {
        if (!ok) throw new AssertionError();
    }
    static void reject(Runnable call) {
        try { call.run(); throw new AssertionError("Expected error"); }
        catch (IllegalStateException | IllegalArgumentException expected) {}
    }
    public static void main(String[] args) throws Exception {
        Path dir=Path.of(args[0]);
        Engine a=new Engine();
        ByteBuffer original;
        try(a; Engine b=new Engine()) {
            reject(a::mesh);
            int rev=a.load(Files.readAllBytes(dir.resolve("ai-create.json")));
            check(rev==1);
            original=a.mesh();
            check(original.getInt(0)==221 && original.getInt(4)==408);
            check(original.limit()==8+12*(221+408));
            reject(()->a.meshInto(ByteBuffer.allocateDirect(8)));
            reject(()->a.meshInto(original.asReadOnlyBuffer()));
            reject(()->a.render(0,32,0,0,false));
            byte[] png=a.render(640,480,30,20,true);
            check(png[1]=='P' && png[2]=='N' && png[3]=='G');
            if(args.length>1) Files.write(Path.of(args[1]),png);
            byte[] before=a.save();
            String edits="[{\"id\":\"lower\",\"set\":{\"bendDeg\":52}}]";
            reject(()->a.apply(2,edits));
            reject(()->a.apply(1,"[{\"id\":\"lower\",\"set\":{\"length\":99}}]"));
            check(Arrays.equals(before,a.save()));
            b.load(before);
            var future=CompletableFuture.runAsync(()->b.step(1200));
            a.step(1200);
            future.join();
            ByteBuffer buffer=ByteBuffer.allocateDirect(a.meshSize());
            check(a.meshInto(buffer).equals(b.mesh()) && !buffer.equals(original));
            for(int i=0;i<221*3;i++) check(Float.isFinite(buffer.getFloat(8+4*i)));
            check(!Arrays.equals(png,a.render(640,480,30,20,true)));
            a.reset();
            check(a.mesh().equals(original) && b.mesh().equals(buffer));
            check(a.apply(rev,edits)==2);
            check(!a.mesh().equals(original));
            try(Engine copy=new Engine()){
                check(copy.load(a.save())==2 && copy.mesh().equals(a.mesh()));
                String rules="[{\"type\":\"ik\",\"chain\":[\"upper\",\"lower\"],\"target\":[3,1,0]}]";
                reject(()->copy.solve(1,rules));
                reject(()->copy.solve(2,"[]"));
                String report=copy.solve(2,rules);
                check(report.contains("\"revision\":3") && report.contains("\"converged\":true"));
                check(!copy.mesh().equals(a.mesh()));
            }
            b.load(Files.readAllBytes(dir.resolve("contact.json")));
            byte[] saved=b.save();
            b.setContacts("[[\"upperVolume\",\"firm\"]]");
            reject(()->b.setContacts("[[\"upperSurface\",\"firm\"]]"));
            reject(()->b.setContacts("[[\"upper\",\"firm\"]]"));
            b.step(30);
            check(b.contacts().contains("\"correctionA\"") && Arrays.equals(saved,b.save()));
            b.reset();
            check(b.contacts().contains("upperVolume"));
            b.setContacts("[]");
            check(b.contacts().equals("[]"));
            check(b.load(Files.readAllBytes(dir.resolve("branch.bfs")))>1);
            check(b.load(Files.readAllBytes(dir.resolve("arm.bfs4")))>2);
        }
        a.close();
        reject(a::save);
        check(original.getInt(0)==221);
        System.out.println("JVM integration OK");
    }
}
