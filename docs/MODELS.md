# Current powertrain and induction contracts

The project aims for stable, plausible driving with existing compatible fields,
without per-vehicle edits, hidden profiles or redistributed assets. Unsupported
topologies/invalid inputs are diagnosed. These are project approximations, not a
reproduction of BeamNG internals. Original raw coefficient units remain unknown.

## Powertrain

Engine torque uses piecewise linear interpolation. Above the last authored
torque point, available torque is zero. Below the first point, torque holds the
first value. Scalar torque remains constant. Turbo `engineDef` uses zero
exhaust drive above its last point. These are provisional project conventions.
Pressure curves retain their endpoint behavior.

The assembled engine's `revLimiterType` selects the project limiter at
`maxRPM`. `soft` tapers combustion torque near that speed, and `hard` cuts it
at the threshold. A missing mode uses hard limiting. Unsupported modes such as
`timeBased` also use hard limiting and produce a configuration diagnostic.

`PowertrainSystem` coordinates independent driveline backends
(`CoupledDriveline`, `HydraulicDriveline`, `NonlinearDctDriveline`, and
`SimpleMechanicalDriveline`) on real crank and wheel inertias without virtual
intermediate rotors (optional JBeam `defaultVirtualInertia` fields are retained
as unmodeled). Velocity Jacobians and their negative transpose route wheel and
mount torque. Supported manual/sequential/DCT and hydraulic paths use shared
passive kernels; ideal ratios, central/branch differentials (open, LSD,
viscous, `locked`, and `activeLock` with optional finite `diffTorqueSplit` in
`(0, 1)` as port 1 share; leaf axle differentials remain symmetric at `0.5`),
and `multiShaft` devices
(modeled as an equal-share splitter across connected ports) compile to maps.

Single-engine recursive branching trees (including multi-axle 6×6/8×8 layouts,
nested differentials, and nested `splitShaft`s) compile up to
`JointCouplingSolver.MAX_CHANNELS = 12` coupled channels. For `n <= 5`,
`JointCouplingSolver` evaluates exact `3^n` active sets; for `6 <= n <= 12`, it
uses a preallocated symmetric Projected Gauss-Seidel (PGS) solver on the same
convex box-constrained quadratic problem. Multi-axle tree behavior and zero
substep allocation are verified on synthetic test rigs, not calibrated against
real-vehicle measurements. Multi-engine shared-wheel hybrids, chained
gearboxes, and downstream `rangeBox` placement remain unsupported. Park/PRND
selector scheduling, pneumatic compressors/reservoirs/air brakes, and
unaccepted multi-channel hydraulic LSD/viscous combinations are not complete.
Hydraulic stator housing torque is not fully applied to the body in every path.

`BaselinePowertrainCompiler.compile(devices, wheels)` defaults to
`CompilePolicy.STRICT`, which rejects unmodeled modes, accessories, and solver
combinations. `PowertrainSystem.finalizeSetup()` uses
`CompilePolicy.DIAGNOSED_FALLBACK` so non-fatal unmodeled features do not
silently fail or brick a drivable vehicle. Every fallback is non-silent: it is
prefixed with `[fallback]`, stored in `PowertrainSystem.fallbackDiagnostics()`,
printed to `stderr`, and surfaced as a warning banner on the client HUD. The
bounded fallback rules are:
- omitted `electricMotor` `inertia` uses a project fallback of `0.1 kg*m^2`
  (explicitly nonpositive or nonfinite `inertia` still rejects);
- `hydrodynamicRetarder` devices without parser-error markers downgrade to a
  pass-through `shaft` (preserving a valid positive `gearRatio`, defaulting to
  `1.0`); retarder braking is not modeled;
- unrecognized string `diffType`/`differentialType` values downgrade to `open`;
- unrecognized terminal accessories directly on a uniquely occupied declared
  combustion-engine port 2 or higher (with no children), as well as terminal
  `compressor` or `hydraulicPump` leaves attached to any resolved parent
  without parser-error markers, are isolated (not simulated);
- duplicate device declarations without parser-error markers where exactly one
  declaration is reachable from a prime mover (while all other declarations
  cannot reach any prime mover even through unresolved duplicates) drop the
  disconnected variant row(s) (genuinely ambiguous duplicates where zero or
  multiple declarations are potentially reachable still reject);
- unconnected off-port branches (no prime mover, no parser or validation
  errors) attached to a single-output ideal connector (`shaft`,
  `torsionReactor`, or `rangeBox`) on a port other than its active
  `outputPortOverride` / default port 1, whenever the active port has a
  wheel-bearing branch, are pruned;
- unloaded dead-end branches (no wheel reference, no prime mover, no parser or
  validation errors) attached to a multi-output carrier or sharing a port with
  a wheel-bearing sibling are pruned;
- redundant shared-port branches whose resolved wheel set is already covered by
  a more specific sibling on the same port (for example a single-tire shaft
  alongside a dually sub-differential covering the same wheel) are pruned;
- multiple wheel-bearing outputs sharing one downstream port on a non-prime-mover
  device are coupled via synthetic 1:1 `locked` coaxial differentials;
- single-output `differential` or `splitShaft` devices (for example after
  isolating an accessory or pruning an unloaded PTO branch) downgrade to a
  pass-through `shaft` retaining the authored `gearRatio` (`1.0` for `splitShaft`);
- nonlinear central viscosity (`viscousExponent != 1`) combined with other
  couplings downgrades `viscousExponent` to `1.0`, while incompatible viscous
  axles or `torqueConverter` downstream LSD/viscous couplings downgrade those
  differentials to `open`.

JBeam `rotators` sections (public syntax reference:
`https://documentation.beamng.com/modding/vehicle/sections/rotators/`) are
adapted as lightweight, non-colliding, tire-free 4-ray hub surrogates mounted on
the authored `node1`–`node2` axis so powertrain shafts and service/parking
brakes can couple to them. Driven `group` physical meshes/propellers are not
directly torqued by this surrogate.

Malformed numbers, cycles, duplicate names, missing or shared wheels, port
conflicts, unresolved modifiers, parser-error records, and inline unknown
devices on a wheel power path always reject under both policies.

At the JBeam asset boundary, `powertrain` table rows whose resolved `disable`
property evaluates to `true` (via scope/row dictionary or `$=` expression) are
skipped before assembly, matching standard JBeam table-scope semantics. A valid
same-named device from a later selected part replaces the complete earlier
device record; this is a Tawami assembly policy, not a claim about upstream
resolution. Repeated declarations from the same part source and parser-error
records remain visible for compiler diagnostics. Callers without reliable
part-source identities retain append behavior.

A terminal `compressor` or `hydraulicPump` directly attached to a uniquely
occupied, declared combustion-engine output port 2 or higher is retained as a
diagnosed accessory while its physical load is ignored. This does not simulate
compressed-air or hydraulic pressure, pneumatic brakes, or hydraulic actuators.
The engine therefore receives no accessory drag from these devices.
Inline, branched, malformed, or otherwise unrecognized accessory topology keeps
the existing drive-rejection behavior. This rule does not classify an engine's
`supercharger` reference as a separate mechanical device.

Explicit authored capacities win. Missing ordinary dry/DCT/centrifugal/lockup
capacities use a maintainer-selected 1.5 reserve on the NA peak, optionally times
the admitted induction gain envelope. This is not a native default or safety
certification. Explicit zero lockup stays zero; hydraulic coefficients are not
multiplied by this dry-capacity policy.

### Electric motor

Tawami defines a single-speed electric drive from rotor torque balance
`J*domega/dt = throttle*T(abs(RPM)) - load - losses`. This is an independent
project design using the existing shaft solver and synthetic tests. No external
implementation, vehicle data or black-box calibration was used for this model.
Example with illustrative values and two wheel names to replace as needed:

```json
{
  "powertrain": [
    ["type","name","inputName","inputIndex"],
    ["electricMotor","motor","dummy",0],
    ["differential","diff","motor",1],
    ["shaft","left","diff",1,{"connectedWheel":"W0"}],
    ["shaft","right","diff",2,{"connectedWheel":"W1"}]
  ],
  "motor": {"inertia":0.12,"maxRPM":14000,"torque":[[0,300],[5000,300],[14000,107]]},
  "diff": {"gearRatio":9,"differentialType":"open"}
}
```

Supply positive inertia (kg m²), positive maxRPM and torque (Nm, constant or
linearly interpolated table). Optional friction and dynamicFriction use the
shared passive losses. The rotor starts at rest, always ready. Positive drive
cuts at maxRPM. The existing combustionTorque telemetry carries motor torque.
Shift up from neutral for forward or down for reverse. Neutral disables drive.
The internal -1/0/+1 selector uses the existing finite coupling at full engagement
with the standard capacity reserve, so it can slip under overload. Put reduction
downstream. No clutch pedal or starter is needed.

The public [electric shift controller documentation](https://documentation.beamng.com/modding/vehicle/vehicle_system/controller/main/vehiclecontroller/shiftlogic-electricmotor/)
supplies the vehicleController field names and defaults for lift-off
(`defaultRegen`, 0.2) and braking (`brakeRegenCoef`, 0.3). Both clamp to [0,1].
Set both to zero to retain only passive losses on lift-off.

Tawami independently combines these inputs as
`min(1, defaultRegen * max(0, 1 - 10 * throttle) + brakeRegenCoef * brake)`.
In gear, this fraction of the current torque envelope opposes rotor motion,
fading linearly below 5% of maxRPM and capped at the impulse needed to stop.
External drive commands omit the global brake input. The regular wheel brakes
remain additive. Only mechanical deceleration is modeled, with no energy
storage or SOC accounting.

### Driver shift control

AT and DCT start in sport automatic selection, and friction-clutch manual and
sequential gearboxes start in manual selection. Select a forward gear from N
with the existing upshift key. S bases its shift points on each gear's
theoretical top speed from engine `maxRPM`, the driven wheels' JBeam tire
radii and the total driveline ratio. The project interpolates between
`lowShiftUpRPM` and `highShiftUpRPM`, and between `lowShiftDownRPM` and
`highShiftDownRPM`, using throttle demand. Each accepts a scalar or a list
indexed by current gear (R, N, 1, 2, ...). Missing or invalid upshift entries
default to 55% of max RPM in first or 40% thereafter at light throttle and
90% at full throttle. Downshifts default to the lower gear's upshift speed
minus a margin (5% of its top speed, capped at 20% of the shift speed).
This also caps authored downshift points to prevent hunting. Coasting pauses
upshifts. Braking
pauses upshifts and raises the downshift point up to 95%, allowing the gearbox
to skip gears on a downshift. The pedals use a 5% dead zone and a 150 ms
scheduling ramp. A short shift interval limits repeated shifts. Sideslip and
wheelspin pause automatic selection, and actual shaft speed guards against
overrevving.
M keeps driver selection. DCT executes clutch handoff and torque management
in either mode. AT blends the effective ratio during a shift, reduces throttle
during upshifts and progressively locks the converter in steady driving.
Manual assists can operate the clutch, blip for a downshift and reduce throttle
on an upshift.

In the Fabric client, M toggles S/M and N toggles the clutch assist used in M.
The optional config keys under `input` are `shiftModeToggle`,
`autoClutchToggle`, `sportMode`, `autoClutch`, `autoRevMatch`, and
`autoUpshiftLift`. The last three default to on, on and off respectively.
`/tawami transmission` provides `sport`, `manual`, `clutch <true|false>`,
`rev-match <true|false>` and `upshift-lift <true|false>` for the driven vehicle.
S always supplies clutch control on a friction-clutch manual, subject to pedal
override. Global fallback parameters live in `DrivingShiftController`. Existing
JBeam `vehicleController` fields can supply shift timing, launch RPM,
clutch rates, throttle reduction and rev-match throttle.
Launch engagement defaults to a ramp from 1.25 to 2 times idle RPM.
Rolling engagement requires both engine and coupled RPM above idle and
reaches full engagement at 1.15 times idle. The larger engagement request
wins, subject to pedal rate limits.

## Turbo

Selected engine.turbocharger resolves an existing dictionary. Valid inputs
automatically enable REQUEST supply and combustion gain; invalid/unsupported
inputs retain NA with a diagnostic. Existing I/F/B/D, pressurePSI, engineDef,
wastegateStart/Limit and optional pressureRatePSI provide project inputs.
I,D must be positive, F/B nonnegative (missing F/B use project zero). Q is the
signed pressurePSI curve sampled from shaft RPM; E is engineDef's third column
at engine RPM. Linear interpolation is used. Axes start at zero and strictly
increase; Q is nondecreasing, starts nonpositive and reaches positive pressure.
Zero-start curves use the positive branch throughout, including zero plateaus.

```text
a=5.902026348688273; beta=12.102414528942916
gamma=28.38325440928861; K=2.0897944225827487
U=(D/I)*E(abs(engineRPM_begin))*P_request/100000
gate=clamp((L-max(0,Q(w)))/(L-S),0,1)
G=1 when Q<0, otherwise K
w'=a*U*G*gate-(beta*F+gamma*B*w*w)/I; w>=0
P_request=running ? max(0,T_available*actualOpening*torqueFactor*max(engineOmega_begin,0)) : 0
demandGain=clamp((controllerThrottle-.01)/.01,0,1)
target=running and engineRPM_begin>0 ? Q(w_begin)*demandGain : 0
rate=target>p_begin ? authoredRiseRateOr25 : 150
p_next=moveToward(p_begin,target,rate*ownerDt)
combustionGain=max(0,1+p_begin*6894.757293168/101325)
```

The torque balance J*w' = drive - losses gives the 1/I dependence if J is
proportional to I. Constant drag and quadratic load are model choices. The
linear supply proxy, 100 kW normalization and gain switch at Q=0 are also
project choices. With beta and gamma fixed, integrating the balance over
each observation window bounds the effective drive gain. We take midpoints
of the low and high interval intersections as a and a*K respectively.
The intervals overlap, so those windows alone do not require two gains.

w is shaft angular velocity (rad/s); p is a signed output-history proxy (PSI),
not physical MAP. Reset initializes both to zero. Combustion gain is applied
once to prepared combustion, excluding starter, friction and external load.
REQUEST excludes mechanical rev-limit cuts but respects explicit torqueFactor,
stall and opening. It is not certified exhaust heat or fuel power.

Owner steps are at most 0.0005f s, with shaft subdivisions <=0.00025 s. RK4,
branch events and analytical zero-supply losses share beginning-step engine
inputs. Pressure advances once; failed advance rolls back axis/output state.
Axis exits reject; out-of-engine-curve RPM temporarily coasts without supply.

Missing gate S uses Qmax/2, missing L uses S+max(1,.05*S). Forward gear arrays
extend their tail; neutral/reverse use componentwise minima. These are project
policies. Near-closed thresholds .01/.02, missing rise25 and release150 are also
uniform project approximations. Partial-opening transients, physical MAP, native
gross torque and all-vehicle accuracy are not certified. Negative gain<1 has
explicit project-assumption status. Historical failed fit goals are not erased.

## Roots supercharger

Only admitted roots/always-engaged inputs activate this path, not simultaneous
turbo+SC. Existing r=gearRatio, k=pressurePSIPer1kRPM, R=pressureRatePSI,
B=boostController, optional SC.maxRPM and engineMaxRPM define the pressure model.

```text
nSC=max(0,engineRPM)*r
Nref=authoredSCmaxRPM if present, otherwise .85*engineMaxRPM*r
target=k*nSC/1000*B(100*u)*min(1,20*clamp(u,0,1))*(1-.35*(nSC/Nref)^2)
q_next=moveToward(q,target,R*dt); q0=0
gain=1+q_begin*6894.757293168/101325
addedViscousDamping=crankLossPer1kRPM*NA_peakTorque*30/(pi*1000)
```

The .35/.85 and 5%-opening interpolation are shared project choices informed
by finite observations. The damping mapping does not assign SI units to the raw
field. Positive over-speed evaluation holds the admitted endpoint, while actual
engine speed/rev limiting remains independent. Reverse/stopped input vents the
proxy. Gain multiplies prepared combustion once; added damping is handled once
by the engine's implicit passive loss step. Output commits only after successful
engine advance. Detailed real MAP, parasitic power and low-opening accuracy are
not certified by this simplified model.
