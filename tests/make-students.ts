// Makes the files in tests/students with the Visualizer's own code. Not needed to use the project.
// Put this file in a clone of Pedro-Pathing/Visualizer (commit 4115cae) and run:
//   npx esbuild make-students.ts --bundle --platform=node --format=esm --outfile=make-students.mjs
//   node make-students.mjs <output folder>
import { writeFileSync, readFileSync } from "node:fs";
import { createDefaultProject, parseProject, robotConfigOf, serializeProject } from "./src/io";
import { DEFAULT_SETTINGS } from "./src/config/defaults";
import { generateJavaCode } from "./src/lib/codegen";

type Point = [number, number];
const out = process.argv[2];
const robot = robotConfigOf(DEFAULT_SETTINGS);

function make(name: string, start: Point, headingDeg: number, paths: { to: Point; controls?: Point[]; heading?: object }[]) {
  const lines = paths.map((path, i) => ({
    kind: "atomic", id: `${name}-${i}`, name: `Path ${i + 1}`, color: "#ffc516",
    endPoint: { x: path.to[0], y: path.to[1] },
    controlPoints: (path.controls ?? []).map(([x, y]) => ({ x, y })),
    heading: path.heading ?? { type: "tangential", reverse: false },
  }));
  const raw = { ...JSON.parse(serializeProject(createDefaultProject(DEFAULT_SETTINGS))),
    startPoint: { x: start[0], y: start[1], headingDeg }, lines, sequence: [] };
  const project = parseProject(JSON.stringify(raw), robot);
  if (!project.ok) throw new Error(project.error);
  writeFileSync(`${out}/${name}.pp.json`, serializeProject(project.doc));
  writeFileSync(`${out}/${name}.txt`, generateJavaCode(project.doc.startPoint, project.doc.lines, "full", false));
}

make("Line", [56, 8], 90, [{ to: [56, 44], heading: { type: "linear", startDeg: 90, endDeg: 180 } }]);
const k = 18 * 0.5523;
make("Circle", [90, 72], 90, [
  { to: [72, 90], controls: [[90, 72 + k], [72 + k, 90]] },
  { to: [54, 72], controls: [[72 - k, 90], [54, 72 + k]] },
  { to: [72, 54], controls: [[54, 72 - k], [72 - k, 54]] },
  { to: [90, 72], controls: [[72 + k, 54], [90, 72 - k]] },
]);
make("Triangle", [48, 48], 0, [{ to: [96, 48] }, { to: [72, 90] }, { to: [48, 48] }]);
make("Loop in one curve", [72, 48], 0, [{ to: [72, 48], controls: [[130, 48], [110, 110], [34, 110], [14, 48]] }]);
make("Loop almost closed", [72, 48], 0, [{ to: [71, 48], controls: [[130, 48], [110, 110], [34, 110], [14, 48]] }]);
