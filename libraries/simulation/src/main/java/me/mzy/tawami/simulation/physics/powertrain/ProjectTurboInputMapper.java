// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.Device;

/** Project mapping of existing selected JBeam fields; admission is not vehicle validation.
 * Original I/F/B/D units are unknown. Defaults are project conventions, not upstream formulas.
 * Runtime uses admitted numeric inputs for the project shaft and combustion-gain model. */
public final class ProjectTurboInputMapper {
    private ProjectTurboInputMapper() {}
    public enum Status { ADMITTED, NOT_EQUIPPED, INVALID_INPUT, UNSUPPORTED_INPUT }
    public record Admission(Status status, Inputs inputs, List<String> diagnostics) {
        public Admission { diagnostics = List.copyOf(diagnostics); }
    }
    public record ScheduledAdmission(Status status, ScheduledInputs inputs, List<String> diagnostics) {
        public ScheduledAdmission { diagnostics = List.copyOf(diagnostics); }
    }
    /** Base gate scalars are the neutral/reverse envelope; the schedule supplies runtime commands. */
    public record ScheduledInputs(Inputs base,ProjectTurboGateSchedule gates) {
        public ProjectTurboShaftSolver newSolver(double initialOmega) { return base.newSolver(initialOmega); }
        public void step(ProjectTurboShaftSolver shaft,double dt,double rpm,double power,int logicalGear) {
            shaft.stepWithGate(dt,rpm,power,gates.startForGear(logicalGear),gates.limitForGear(logicalGear));
        }
    }
    public record Inputs(double inertia, double frictionCoef, double backPressureCoef,
                         double maxExhaustPower, double gateStart, double gateLimit, double engineMaxRPM,
                         double[] qRPM, double[] qPSI, double[] eRPM, double[] eThird,
                         double pressureRiseRatePSI) {
        public Inputs { qRPM=qRPM.clone(); qPSI=qPSI.clone(); eRPM=eRPM.clone(); eThird=eThird.clone(); }
        /** Existing callers need no new field; missing compatible rate uses project policy. */
        public Inputs(double inertia,double frictionCoef,double backPressureCoef,double maxExhaustPower,
                double gateStart,double gateLimit,double engineMaxRPM,double[] qRPM,double[] qPSI,double[] eRPM,double[] eThird) {
            this(inertia,frictionCoef,backPressureCoef,maxExhaustPower,gateStart,gateLimit,engineMaxRPM,
                    qRPM,qPSI,eRPM,eThird,ProjectTurboPressureOutput.DEFAULT_RISE_RATE_PSI_PER_SECOND);
        }
        @Override public double[] qRPM() { return qRPM.clone(); }
        @Override public double[] qPSI() { return qPSI.clone(); }
        @Override public double[] eRPM() { return eRPM.clone(); }
        @Override public double[] eThird() { return eThird.clone(); }
        public ProjectTurboShaftSolver newSolver(double initialOmega) {
            return new ProjectTurboShaftSolver(inertia,frictionCoef,backPressureCoef,maxExhaustPower,
                    gateStart,gateLimit,qRPM,qPSI,eRPM,eThird,initialOmega);
        }
    }
    public static Admission admit(Device engine, Map<String,Object> turbo, List<String> inputNotices) {
        var result=admitInternal(engine,turbo,inputNotices,false);
        return new Admission(result.status(),result.inputs()==null?null:result.inputs().base(),result.diagnostics());
    }
    /** Isolated scheduled mapping; caller must resolve an authoritative logical gear each step. */
    public static ScheduledAdmission admitScheduled(Device engine, Map<String,Object> turbo,
                                                    List<String> inputNotices) {
        return admitInternal(engine,turbo,inputNotices,true);
    }
    private static ScheduledAdmission admitInternal(Device engine, Map<String,Object> turbo,
                                                    List<String> inputNotices, boolean scheduled) {
        var notes = new ArrayList<String>();
        try {
            require(engine != null, "engine must resolve exactly once");
            supported(engine.type().equals("combustionEngine"),"engine type is unsupported");
            notes.addAll(inputNotices);
            require(!engine.parameters().containsKey("!parseError") && !engine.parameters().containsKey("!identityConflict"),
                    "engine parse or identity conflict");
            Object reference=engine.parameters().get("turbocharger");
            if(reference==null) return new ScheduledAdmission(Status.NOT_EQUIPPED,null,List.of("engine has no turbocharger reference"));
            supported(reference instanceof String,"turbocharger reference must be a dictionary name");
            String name=(String)reference;
            require(!name.isBlank(),"empty turbocharger reference");
            require(turbo != null,"referenced turbo dictionary missing or not an object");
            for(String key:turbo.keySet()) if(key.length()>2 && key.charAt(0)=='$'
                    && "+*<>".indexOf(key.charAt(1))>=0 && List.of("inertia","frictionCoef","backPressureCoef",
                    "maxExhaustPower","pressurePSI","engineDef","wastegateStart","wastegateLimit","pressureRatePSI").contains(key.substring(2)))
                require(false,"unapplied modifier: "+key);
            double maxRPM=number(engine.parameters(),"maxRPM");
            require(maxRPM>0,"engine maxRPM must be positive");
            double i=number(turbo,"inertia"), d=number(turbo,"maxExhaustPower");
            require(i>0 && d>=0,"inertia must be positive and maxExhaustPower nonnegative");
            supported(d>0,"zero exhaust drive is outside this shaft constructor");
            double f=optional(turbo,"frictionCoef",0,notes), b=optional(turbo,"backPressureCoef",0,notes);
            require(f>=0 && b>=0,"loss coefficients must be nonnegative");
            double riseRate=optional(turbo,"pressureRatePSI",ProjectTurboPressureOutput.DEFAULT_RISE_RATE_PSI_PER_SECOND,notes);
            require(riseRate>0,"pressureRatePSI must be positive");
            double[][] q=table(turbo,"pressurePSI",1), e=table(turbo,"engineDef",2);
            supported(q[0][0]==0 && e[0][0]==0,"candidate requires RPM axes starting at zero");
            for(int n=1;n<q[1].length;n++) supported(q[1][n]>=q[1][n-1],"candidate requires nondecreasing pressurePSI");
            supported(q[1][0]<=0 && q[1][q[1].length-1]>0,"pressurePSI must start nonpositive and reach positive pressure");
            for(double value:e[1]) require(value>=0,"negative exhaust factor");
            if(!scheduled) {
                supported(!(turbo.get("wastegateStart") instanceof List<?>) && !(turbo.get("wastegateLimit") instanceof List<?>),
                        "per-gear wastegate requires a gear selector");
            }
            ProjectTurboGateSchedule gates;
            try { gates=ProjectTurboGateSchedule.from(turbo,q[1][q[1].length-1],notes); }
            catch(IllegalArgumentException failure) { throw new Rejected(Status.INVALID_INPUT,failure.getMessage()); }
            double s=gates.startForGear(0),l=gates.limitForGear(0);
            var inputs=new Inputs(i,f,b,d,s,l,maxRPM,q[0],q[1],e[0],e[1],riseRate);
            try {
                inputs.newSolver(0); // Align admission with constructor arithmetic, including overflow checks.
            } catch(IllegalArgumentException failure) {
                throw new Rejected(Status.INVALID_INPUT,"shaft construction rejected: "+failure.getMessage());
            }
            notes.add("shaft inputs admitted; pressure, torque and vehicle compatibility remain unvalidated");
            notes.add("project near-closed demand/reopen pressure proxy; native partial-opening transients and torque remain unvalidated");
            return new ScheduledAdmission(Status.ADMITTED,new ScheduledInputs(inputs,gates),notes);
        } catch(Rejected failure) {
            notes.add(failure.getMessage());
            return new ScheduledAdmission(failure.status,null,notes);
        }
    }
    private static double number(Map<String,Object> map,String key) {
        Object value=map.get(key);
        require(value instanceof Number && Double.isFinite(((Number)value).doubleValue()),"missing or invalid numeric field: "+key);
        return ((Number)value).doubleValue();
    }
    private static double optional(Map<String,Object> map,String key,double fallback,List<String> notes) {
        if(map.containsKey(key)) return number(map,key);
        notes.add("project default "+key+"="+fallback);
        return fallback;
    }
    private static double[][] table(Map<String,Object> map,String key,int valueColumn) {
        Object value=map.get(key);
        require(value instanceof List<?> && ((List<?>)value).size()>=2,"missing or short table: "+key);
        var rows=(List<?>)value;
        if(rows.getFirst() instanceof List<?> first && !first.isEmpty())
            supported(!(first.getFirst() instanceof String),"header rows unsupported: "+key);
        double[][] result=new double[2][rows.size()];
        for(int n=0;n<rows.size();n++) {
            require(rows.get(n) instanceof List<?> && ((List<?>)rows.get(n)).size()>valueColumn,"invalid table row: "+key);
            var row=(List<?>)rows.get(n);
            for(int col=0;col<2;col++) {
                Object cell=row.get(col==0?0:valueColumn);
                require(cell instanceof Number && Double.isFinite(((Number)cell).doubleValue()),"invalid table cell: "+key);
                result[col][n]=((Number)cell).doubleValue();
            }
            require(result[0][n]>=0 && (n==0 || result[0][n]>result[0][n-1]),"RPM axis must be nonnegative and strictly increasing: "+key);
        }
        return result;
    }
    private static void require(boolean condition,String reason) { if(!condition) throw new Rejected(Status.INVALID_INPUT,reason); }
    private static void supported(boolean condition,String reason) { if(!condition) throw new Rejected(Status.UNSUPPORTED_INPUT,reason); }
    private static final class Rejected extends RuntimeException {
        final Status status;
        Rejected(Status status,String reason) { super(reason); this.status=status; }
    }
}
