import bfs.Engine;
import java.nio.file.Files;
import java.nio.file.Path;

class ContactDemo {
    public static void main(String[] args) throws Exception {
        Path out = Path.of(args[0]);
        Files.createDirectories(out);
        try (Engine e = new Engine()) {
            e.load(Files.readAllBytes(Path.of("examples/contact.json")));
            e.setContacts("[[\"upperVolume\",\"firm\"]]");
            Files.write(out.resolve("before.png"), e.render(480,360,0,0,false));
            e.step(1);
            System.out.println(e.contacts());
            e.step(119);
            Files.write(out.resolve("pressed.png"), e.render(480,360,0,0,false));
            System.out.println(e.contacts());
            e.setContacts("[]");
            e.step(240);
            Files.write(out.resolve("release.png"), e.render(480,360,0,0,false));
        }
    }
}
