package me.mzy.tawami.simulation.physics;

import java.io.BufferedWriter;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardOpenOption;
import java.util.IdentityHashMap;
import java.util.List;

/** Manual capture only. Sample at joined solver barriers, never inside a force kernel. */
final class ImpactTrace implements PhysicsWorld.StageHook {
    private static final String[] STAGES = {"integrated", "soft", "terrain"};
    private static final String[] TYPES = {"normal", "support", "bounded", "anisotropic", "pressured"};
    private final IdentityHashMap<SoftBodyVehicle, History> histories = new IdentityHashMap<>();
    private long sequence;

    @Override
    public void sample(List<SoftBodyVehicle> vehicles, int stage) {
        for (int i = 0; i < vehicles.size(); i++) {
            SoftBodyVehicle vehicle = vehicles.get(i);
            if (vehicle.nodes.count == 0) continue;
            History history = histories.get(vehicle);
            if (history == null) {
                history = new History(vehicle, histories.size());
                histories.put(vehicle, history);
            }
            history.sample(sequence, stage);
        }
        if (stage == 2) sequence++;
    }

    private static double squared(double x, double y, double z) {
        return x*x + y*y + z*z;
    }

    private static double score(double value) {
        return Double.isFinite(value) ? value : Double.POSITIVE_INFINITY;
    }

    private static final class History {
        final int id;
        final NodeContainer n;
        final BeamContainer[] families;
        final double[][] initialLength = new double[TYPES.length][];
        final Row[] ring = new Row[6000];
        final Peak speed = new Peak("speed"), stretch = new Peak("stretch"), first = new Peak("first");
        final float[] px, py, pz;
        final Row scratch = new Row();
        long cursor;
        long trigger = -1;

        History(SoftBodyVehicle vehicle, int id) {
            this.id = id;
            n = vehicle.nodes;
            families = new BeamContainer[]{vehicle.normalBeams, vehicle.supportBeams,
                    vehicle.boundedBeams, vehicle.anisotropicBeams, vehicle.pressuredBeams};
            for (int f = 0; f < families.length; f++) initialLength[f] = new double[families[f].count];
            px = new float[n.count];
            py = new float[n.count];
            pz = new float[n.count];
        }

        void sample(long sequence, int stage) {
            if (n.count != px.length) return;
            boolean frozen = trigger >= 0 && sequence > trigger + 500;
            Row r = frozen ? scratch : ring[(int)(cursor % ring.length)];
            if (r == null) ring[(int)(cursor % ring.length)] = r = new Row();
            r.sequence = sequence;
            r.stage = stage;
            double mass = 0, vx = 0, vy = 0, vz = 0, kinetic = 0;
            for (int i = 0; i < n.count; i++) {
                double m = n.mass[i];
                mass += m;
                vx += m*n.velX[i];
                vy += m*n.velY[i];
                vz += m*n.velZ[i];
                kinetic += 0.5*m*squared(n.velX[i], n.velY[i], n.velZ[i]);
            }
            if (mass > 0) {
                vx /= mass;
                vy /= mass;
                vz /= mass;
            }
            r.kinetic = kinetic;
            double fastest = -1, push = 0;
            r.pushed = -1;
            for (int i = 0; i < n.count; i++) {
                double v = score(squared(n.velX[i]-vx, n.velY[i]-vy, n.velZ[i]-vz));
                if (v > fastest) {
                    fastest = v;
                    r.fast = i;
                }
                if (stage != 0) {
                    double d = score(squared(n.posX[i]-px[i], n.posY[i]-py[i], n.posZ[i]-pz[i]));
                    if (d > push) {
                        push = d;
                        r.pushed = i;
                    }
                }
            }
            r.speed = Math.sqrt(fastest);
            r.push = Math.sqrt(push);
            if (stage != 2) {
                System.arraycopy(n.posX, 0, px, 0, n.count);
                System.arraycopy(n.posY, 0, py, 0, n.count);
                System.arraycopy(n.posZ, 0, pz, 0, n.count);
            }
            r.elastic = 0;
            r.ratio = 0;
            r.family = r.beam = -1;
            for (int f = 0; f < families.length; f++) {
                BeamContainer b = families[f];
                for (int i = 0; i < b.count; i++) {
                    if (b.broken[i]) continue;
                    int a = b.node1[i], c = b.node2[i];
                    double length = Math.sqrt(squared(n.posX[a]-n.posX[c], n.posY[a]-n.posY[c], n.posZ[a]-n.posZ[c]));
                    double delta = length - b.restLength[i]*b.actuationRatio[i];
                    if (f == 0) r.elastic += 0.5*b.spring[i]*delta*delta;
                    // Preloaded members can already exceed twice their authored rest length at spawn.
                    if (i >= initialLength[f].length) continue;
                    if (cursor == 0) initialLength[f][i] = length;
                    if (initialLength[f][i] <= 1e-6) continue;
                    double ratio = score(length / initialLength[f][i]);
                    if (ratio > r.ratio) {
                        r.ratio = ratio;
                        r.family = f;
                        r.beam = i;
                    }
                }
            }
            speed.consider(r.speed, r, this);
            stretch.consider(r.ratio, r, this);
            if (trigger < 0 && (r.speed > 180 || r.ratio > 2)) {
                trigger = sequence;
                first.consider(0, r, this);
            }
            if (!frozen) cursor++;
        }
    }

    private static final class Row {
        long sequence;
        int stage, fast, pushed, family, beam;
        double kinetic, elastic, speed, push, ratio;
    }

    private static final class Peak {
        final String kind;
        double maximum = -1;
        long sequence;
        int stage;
        final float[][] nodes = new float[6][];
        final float[][][] beams = new float[TYPES.length][3][];
        final boolean[][] broken = new boolean[TYPES.length][];
        String vertices = "";

        Peak(String kind) { this.kind = kind; }

        void consider(double value, Row r, History h) {
            if (value <= maximum) return;
            maximum = value;
            sequence = r.sequence;
            stage = r.stage;
            NodeContainer n = h.n;
            float[][] source = {n.posX, n.posY, n.posZ, n.velX, n.velY, n.velZ};
            for (int k = 0; k < nodes.length; k++) {
                if (nodes[k] == null) nodes[k] = new float[n.count];
                System.arraycopy(source[k], 0, nodes[k], 0, n.count);
            }
            for (int f = 0; f < beams.length; f++) {
                BeamContainer b = h.families[f];
                if (broken[f] == null || broken[f].length != b.count) {
                    broken[f] = new boolean[b.count];
                    beams[f] = new float[3][b.count];
                }
                System.arraycopy(b.broken, 0, broken[f], 0, b.count);
                System.arraycopy(b.restLength, 0, beams[f][0], 0, b.count);
                System.arraycopy(b.actuationRatio, 0, beams[f][1], 0, b.count);
                System.arraycopy(b.deform, 0, beams[f][2], 0, b.count);
            }
        }
    }

    private record Node(String name, int part, int wheel, float mass) {}
    private record Beam(int a, int b, float base, float spring, float damp, float limit, float strength) {}
    private record Saved(int id, Row[] rows, long cursor, long trigger, Node[] nodes, Beam[][] beams, Peak[] peaks) {}
    private final List<Saved> saved = new java.util.ArrayList<>();

    // Detach metadata and evaluate bindings once at the client barrier. The writer never reads live arrays.
    void finish() {
        histories.forEach((v, h) -> {
            NodeContainer n = h.n;
            if (h.cursor == 0 || n.count != h.px.length) return;
            Node[] nodes = new Node[n.count];
            for (int i = 0; i < nodes.length; i++) {
                nodes[i] = new Node(n.names[i], n.partId[i], n.wheelId[i], n.mass[i]);
            }
            Beam[][] beams = new Beam[TYPES.length][];
            for (int f = 0; f < beams.length; f++) {
                BeamContainer b = h.families[f];
                beams[f] = new Beam[b.count];
                for (int i = 0; i < b.count; i++) {
                    beams[f][i] = new Beam(b.node1[i], b.node2[i], b.baseRestLength[i],
                            b.spring[i], b.damp[i], b.maxDeform[i], b.strength[i]);
                }
            }
            Peak[] peaks = h.trigger < 0 ? new Peak[]{h.speed, h.stretch} : new Peak[]{h.first, h.speed, h.stretch};
            for (Peak p : peaks) p.vertices = vertexPeaks(v.flexbodies, p.nodes, prefix(h.id, p));
            saved.add(new Saved(h.id, h.ring, h.cursor, h.trigger, nodes, beams, peaks));
        });
        histories.clear();
    }

    private static String quote(String s) {
        return "\"" + String.valueOf(s).replace("\"", "\"\"") + "\"";
    }

    private static String prefix(int id, Peak p) {
        return id + "," + p.kind + "," + p.sequence + "," + STAGES[p.stage] + ",";
    }

    // Mirror softbody_skinning_core.glsl for deforming bindings only. Rank by offset from the center node.
    static String vertexPeaks(FlexbodyContainer f, float[][] pos, String prefix) {
        if (!f.isSkinningBound || f.meshVertexStarts.length != f.meshCount || f.vUseCrossZ == null) return "";
        StringBuilder out = new StringBuilder();
        float[] x = pos[0], y = pos[1], z = pos[2];
        for (int m = 0; m < f.meshCount; m++) {
            if (f.propIndex[m] >= 0) continue;
            int end = m+1 < f.meshCount ? f.meshVertexStarts[m+1] : f.totalVertexCount;
            double best = -1, bx = 0, by = 0, bz = 0;
            int winner = -1;
            for (int i = f.meshVertexStarts[m]; i < end; i++) {
                int c = f.vCenterNode[i], a = f.vVxNode[i], b = f.vVyNode[i], d = f.vVzNode[i];
                if (!f.vUseCrossZ[i] && d < 0) continue;
                if (Math.min(c, Math.min(a,b)) < 0 || Math.max(Math.max(c,d), Math.max(a,b)) >= x.length) continue;
                double ax = x[a]-x[c], ay = y[a]-y[c], az = z[a]-z[c];
                double ux = x[b]-x[c], uy = y[b]-y[c], uz = z[b]-z[c];
                double dx, dy, dz;
                if (d >= 0) {
                    dx = x[d]-x[c]; dy = y[d]-y[c]; dz = z[d]-z[c];
                } else {
                    dx = ay*uz-az*uy; dy = az*ux-ax*uz; dz = ax*uy-ay*ux;
                    double area = Math.sqrt(squared(dx,dy,dz));
                    double t = Math.clamp((area / Math.max(f.vRestCrossLength[i], 1e-6) - .05)/.20, 0, 1);
                    double scale = area > 1e-5 ? t*t*(3-2*t)/area : 0;
                    dx *= scale; dy *= scale; dz *= scale;
                }
                double u = f.vWeightX[i], v = f.vWeightY[i], w = f.vWeightZ[i];
                double rx = ax*u + ux*v + dx*w, ry = ay*u + uy*v + dy*w, rz = az*u + uz*v + dz*w;
                double distance = score(squared(rx,ry,rz));
                if (distance > best) {
                    best = distance;
                    winner = i;
                    bx = x[c]+rx; by = y[c]+ry; bz = z[c]+rz;
                }
            }
            int i = winner;
            if (i >= 0) out.append(prefix).append(quote(f.meshName[m])).append(',').append(m).append(',')
                    .append(i).append(',').append(i-f.meshVertexStarts[m]).append(',').append(Math.sqrt(best))
                    .append(',').append(bx).append(',').append(by).append(',').append(bz)
                    .append(',').append(f.vCenterNode[i]).append(',').append(f.vVxNode[i]).append(',')
                    .append(f.vVyNode[i]).append(',').append(f.vVzNode[i]).append(',').append(f.vWeightX[i])
                    .append(',').append(f.vWeightY[i]).append(',').append(f.vWeightZ[i]).append('\n');
        }
        return out.toString();
    }

    private static BufferedWriter open(Path dir, String name) throws IOException {
        return Files.newBufferedWriter(dir.resolve(name + ".csv"), StandardOpenOption.CREATE_NEW);
    }

    void write(Path dir, String name) throws IOException {
        try (var stages = open(dir, name+"-impact"); var nodes = open(dir, name+"-nodes");
             var beams = open(dir, name+"-beams"); var vertices = open(dir, name+"-vertices")) {
            stages.write("vehicle,sequence,stage,trigger_sequence,kinetic_J,normal_elastic_J,fast_node,relative_mps,pushed_node,push_m,family,beam,length_over_initial\n");
            String head = "vehicle,peak,sequence,stage,";
            nodes.write(head+"node,name,part,wheel,mass,x,y,z,vx,vy,vz\n");
            beams.write(head+"family,beam,a,b,broken,length,base,rest,actuation,spring,damp,yield,max_yield,strength,length_over_base\n");
            vertices.write(head+"mesh,mesh_id,vertex,mesh_vertex,offset_m,x,y,z,center,vx_node,vy_node,vz_node,u,v,w\n");
            for (Saved s : saved) {
                for (long j = Math.max(0, s.cursor-s.rows.length); j < s.cursor; j++) {
                    Row r = s.rows[(int)(j%s.rows.length)];
                    stages.write(s.id+","+r.sequence+","+STAGES[r.stage]+","+s.trigger+","+r.kinetic+","+r.elastic+","
                            +r.fast+","+r.speed+","+r.pushed+","+r.push+","+(r.family < 0 ? "" : TYPES[r.family])
                            +","+r.beam+","+r.ratio+"\n");
                }
                for (Peak p : s.peaks) {
                    String prefix = prefix(s.id,p);
                    vertices.write(p.vertices);
                    float[][] x = p.nodes;
                    for (int i = 0; i < s.nodes.length; i++) {
                        Node n = s.nodes[i];
                        nodes.write(prefix+i+","+quote(n.name)+","+n.part+","+n.wheel+","+n.mass+","
                                +x[0][i]+","+x[1][i]+","+x[2][i]+","+x[3][i]+","+x[4][i]+","+x[5][i]+"\n");
                    }
                    for (int f = 0; f < TYPES.length; f++) {
                        for (int i = 0; i < Math.min(s.beams[f].length, p.broken[f].length); i++) {
                            Beam b = s.beams[f][i];
                            double len = Math.sqrt(squared(x[0][b.a]-x[0][b.b], x[1][b.a]-x[1][b.b], x[2][b.a]-x[2][b.b]));
                            beams.write(prefix+TYPES[f]+","+i+","+b.a+","+b.b+","+p.broken[f][i]+","+len+","+b.base+","
                                    +p.beams[f][0][i]+","+p.beams[f][1][i]+","+b.spring+","+b.damp+","+p.beams[f][2][i]
                                    +","+b.limit+","+b.strength+","+(len/b.base)+"\n");
                        }
                    }
                }
            }
        }
    }
}
