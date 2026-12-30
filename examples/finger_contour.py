"""Shape joint and pulp sections, bind flexion creases in rest coordinates."""
import json
from pathlib import Path

root = Path(__file__).resolve().parent
model = json.loads((root / "finger_oval.bfsu").read_text())
points, units = model["points"], model["units"]
# Scale each complete station about the hinge axis to keep radial faces planar.
scales = {0:1.02, 42:1.16, 67:1.04, 82:1.09}
for name, point in points.items():
    x, y, z = point
    if x in scales:
        point[1:] = [y*scales[x], z*scales[x]]

appearance = json.loads((root / "finger_oval.skin.json").read_text())
appearance["nailUV"] = {
    name: [[(points[k][0]-79.8)/7.5, points[k][2]/4.6] for k in units[name]["points"]]
    for name in appearance["nailUV"]
}
# A binding spans both sides of a ring. Edges 1 and 3 run along the finger.
appearance["creases"] = [
    dict(ring=i, faces=[f"surface{j}_{k}" for j in (i-1,i)], spanMM=6.5)
    for i in (1,2) for k in range(3,8)
]
appearance["rollDeg"] = 37
for ext, obj in [("bfsu",model),("skin.json",appearance)]:
    (root/f"finger_contour.{ext}").write_text(json.dumps(obj,indent=2)+"\n")
motion=(root/"finger_oval.jsonl").read_text()
(root/"finger_contour.jsonl").write_text(motion.replace("finger_oval.bfsu","finger_contour.bfsu"))
