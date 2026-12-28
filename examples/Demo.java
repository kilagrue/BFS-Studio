import bfs.Engine;
import java.nio.ByteBuffer;
import java.nio.file.*;

class Demo {
    public static void main(String[] args) throws Exception {
        try (Engine engine = new Engine()) {
            int revision = engine.load(Files.readAllBytes(Path.of("examples/ai-create.json")));
            revision = engine.apply(revision, "[{\"id\":\"lower\",\"set\":{\"bendDeg\":55}}]");
            engine.step(120);
            ByteBuffer mesh = engine.mesh();
            System.out.printf("revision %d, points %d, triangles %d%n",
                revision, mesh.getInt(), mesh.getInt());
            Files.write(Path.of("pose.png"), engine.render(960,720,30,20,true),
                StandardOpenOption.CREATE_NEW);
            Files.write(Path.of("pose.bfs4"), engine.save(), StandardOpenOption.CREATE_NEW);
        }
    }
}
