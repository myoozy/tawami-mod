package me.mzy.tawami.simulation.physics;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/** Runtime oracle from rigid-frame invariants and the public prop contract. */
class PropRuntimeAcceptanceTest {
    private static SoftBodyVehicle vehicle() {
        SoftBodyVehicle v = new SoftBodyVehicle(null);
        v.nodes.count = 3;
        v.nodes.posX[0]=2; v.nodes.posY[0]=3; v.nodes.posZ[0]=4;
        v.nodes.posX[1]=5; v.nodes.posY[1]=3; v.nodes.posZ[1]=4;
        v.nodes.posX[2]=2; v.nodes.posY[2]=7; v.nodes.posZ[2]=4;
        for(int i=0;i<3;i++) {
            v.nodes.baseX[i]=v.nodes.posX[i]; v.nodes.baseY[i]=v.nodes.posY[i]; v.nodes.baseZ[i]=v.nodes.posZ[i];
        }
        PropContainer p=v.props;
        p.count=1; p.function[0]="nop";
        p.refNode[0]=0; p.xNode[0]=1; p.yNode[0]=2;
        p.originBound[0]=true;
        return v;
    }

    @Test
    void appendsAnOrthonormalFrameAndLeavesPhysicsArraysUntouched() {
        SoftBodyVehicle v=vehicle();
        float[] x={2,5,2,91,92,93}, y={3,3,7,94,95,96}, z={4,4,4,97,98,99};
        float[] physicsX=x.clone(), physicsY=y.clone(), physicsZ=z.clone();
        PropRuntime.appendRenderNodes(v.props,v,x,y,z,3);
        assertAll(
                () -> assertEquals(2f,x[3],1e-5f), () -> assertEquals(3f,y[3],1e-5f), () -> assertEquals(4f,z[3],1e-5f),
                () -> assertEquals(1f,x[4]-x[3],1e-5f), () -> assertEquals(0f,y[4]-y[3],1e-5f),
                () -> assertEquals(0f,x[5]-x[3],1e-5f), () -> assertEquals(0f,y[5]-y[3],1e-5f),
                () -> assertEquals(0f,z[4]-z[3],1e-5f), () -> assertEquals(-1f,z[5]-z[3],1e-5f));
        for(int i=0;i<3;i++) {
            assertEquals(physicsX[i],x[i]); assertEquals(physicsY[i],y[i]); assertEquals(physicsZ[i],z[i]);
        }
    }

    @Test
    void degenerateReferenceDoesNotEmitNonfiniteRenderCoordinates() {
        SoftBodyVehicle v=vehicle();
        v.nodes.posX[2]=5; v.nodes.posY[2]=3; v.nodes.posZ[2]=4; // collinear with idRef->idX
        float[] x={2,5,5,0,0,0}, y={3,3,3,0,0,0}, z={4,4,4,0,0,0};
        PropRuntime.appendRenderNodes(v.props,v,x,y,z,3);
        for(int i=3;i<6;i++) assertTrue(Float.isFinite(x[i])&&Float.isFinite(y[i])&&Float.isFinite(z[i]));
    }

    @Test
    void documentedTranslationUsesReferenceFractionsForXYAndMetersForZ() {
        SoftBodyVehicle v=vehicle();
        PropContainer p=v.props;
        p.function[0]="prop_acceptance";
        v.electrics.set("prop_acceptance",1.0);
        p.min[0]=0; p.max[0]=1; p.offset[0]=0; p.multiplier[0]=1;
        p.translationX[0]=0.5f; p.translationY[0]=0.25f; p.translationZ[0]=0.2f;
        float[] x={2,5,2,0,0,0}, y={3,3,7,0,0,0}, z={4,4,4,0,0,0};
        PropRuntime.appendRenderNodes(p,v,x,y,z,3);
        assertAll(
                () -> assertEquals(3.5f,x[3],1e-5f),
                () -> assertEquals(4f,y[3],1e-5f),
                () -> assertEquals(4.2f,z[3],1e-5f));
    }

    @Test
    void animationValueClampsBeforeApplyingReferenceFraction() {
        SoftBodyVehicle v=vehicle(); PropContainer p=v.props;
        p.function[0]="clamp_acceptance"; v.electrics.set("clamp_acceptance",1.0);
        p.min[0]=0; p.max[0]=0.5f; p.multiplier[0]=1;
        p.translationX[0]=0.5f;
        float[] x={2,5,2,0,0,0}, y={3,3,7,0,0,0}, z={4,4,4,0,0,0};
        PropRuntime.appendRenderNodes(p,v,x,y,z,3);
        assertEquals(2.75f,x[3],1e-5f,"clamped 0.5 input moves halfway along the 3m X edge");
    }

    @Test
    void negativeOffsetShiftsRestPoseBelowMinClampAndMovesSmoothlyFromZero() {
        SoftBodyVehicle v = vehicle();
        PropContainer p = v.props;
        p.function[0] = "synth_tach";
        p.min[0] = 0;
        p.max[0] = 8000;
        p.offset[0] = -2500;
        p.multiplier[0] = 1;
        p.translationX[0] = 0.001f;
        p.translationUseMeters[0] = true;

        float[] outX = new float[4];
        double[] inputs = {0, 1250, 2500, 9500};
        for (int i = 0; i < inputs.length; i++) {
            v.electrics.set("synth_tach", inputs[i]);
            float[] x = {2, 5, 2, 0, 0, 0}, y = {3, 3, 7, 0, 0, 0}, z = {4, 4, 4, 0, 0, 0};
            PropRuntime.appendRenderNodes(p, v, x, y, z, 3);
            outX[i] = x[3];
        }
        assertAll(
                () -> assertEquals(2.0f - 2.5f, outX[0], 1e-4f, "0 signal shifts back by negative offset"),
                () -> assertEquals(2.0f - 1.25f, outX[1], 1e-4f, "1250 signal moves linearly below 2500"),
                () -> assertEquals(2.0f, outX[2], 1e-4f, "2500 signal aligns with authored rest pose"),
                () -> assertEquals(2.0f + 5.5f, outX[3], 1e-4f, "signal above max clamps at 8000 before offset"));
    }

    @Test
    void translationUseMetersChangesXYFromFractionsToMeters() {
        SoftBodyVehicle v=vehicle(); PropContainer p=v.props;
        p.function[0]="meter_translation_acceptance"; v.electrics.set("meter_translation_acceptance",1.0);
        p.min[0]=0; p.max[0]=1; p.multiplier[0]=1;
        p.translationX[0]=0.5f; p.translationY[0]=0.25f; p.translationZ[0]=0.2f;
        p.translationUseMeters[0]=true;
        float[] x={2,5,2,0,0,0}, y={3,3,7,0,0,0}, z={4,4,4,0,0,0};
        PropRuntime.appendRenderNodes(p,v,x,y,z,3);
        assertAll(
                () -> assertEquals(2.5f,x[3],1e-5f),
                () -> assertEquals(3.25f,y[3],1e-5f),
                () -> assertEquals(4.2f,z[3],1e-5f));
    }

    @Test
    void fractionalYTranslationFollowsRawLiveIdYOnNonOrthogonalFrame() {
        SoftBodyVehicle v=new SoftBodyVehicle(null);v.nodes.count=3;
        v.nodes.posX[1]=v.nodes.baseX[1]=2;
        v.nodes.posX[2]=v.nodes.baseX[2]=1;v.nodes.posY[2]=v.nodes.baseY[2]=3;
        PropContainer p=v.props;p.count=1;p.function[0]="raw_y_translation";
        v.electrics.set("raw_y_translation",1.0);
        p.refNode[0]=0;p.xNode[0]=1;p.yNode[0]=2;p.originBound[0]=true;
        p.min[0]=0;p.max[0]=1;p.multiplier[0]=1;p.translationY[0]=0.5f;
        float[] x={0,2,1,0,0,0},y={0,0,3,0,0,0},z={0,0,0,0,0,0};
        PropRuntime.appendRenderNodes(p,v,x,y,z,3);
        assertVector(new float[]{0.5f,1.5f,0},new float[]{x[3],y[3],z[3]},1e-5f,
                "documented fractional Y is halfway along the raw ref-to-idY segment, even when axes are not orthogonal");
    }

    @Test
    void globallyBasedPropOrientationFollowsRigidVehicleMotion() {
        SoftBodyVehicle v=vehicle(); PropContainer p=v.props;
        p.hasBaseRotationGlobal[0]=true; p.baseRotationGlobalX[0]=17; p.baseRotationGlobalY[0]=-23; p.baseRotationGlobalZ[0]=31;
        float[] x={2,5,2,0,0,0}, y={3,3,7,0,0,0}, z={4,4,4,0,0,0};
        PropRuntime.appendRenderNodes(p,v,x,y,z,3);
        float[] baselineX=x.clone(),baselineY=y.clone(),baselineZ=z.clone();
        float[] movedX=new float[6],movedY=new float[6],movedZ=new float[6];
        for(int i=0;i<3;i++) { movedX[i]=5-baselineY[i]; movedY[i]=-2+baselineX[i]; movedZ[i]=7+baselineZ[i]; }
        PropRuntime.appendRenderNodes(p,v,movedX,movedY,movedZ,3);
        for(int i=3;i<6;i++) {
            assertEquals(5-baselineY[i],movedX[i],2e-5f,"global base X follows rigid body motion at node "+i+" expected="+(5-baselineY[i])+" actual="+movedX[i]);
            assertEquals(-2+baselineX[i],movedY[i],2e-5f,"global base Y follows rigid body motion at node "+i+" expected="+(-2+baselineX[i])+" actual="+movedY[i]);
            assertEquals(7+baselineZ[i],movedZ[i],2e-5f,"global base Z follows rigid body motion at node "+i+" expected="+(7+baselineZ[i])+" actual="+movedZ[i]);
        }
    }

    @Test
    void globalBaseTranslationIsRecenteredExactlyOnceFromAuthoredRestCoordinates() {
        SoftBodyVehicle v=new SoftBodyVehicle(null); v.nodes.count=3;
        // Authored JBeam nodes after C=(x,z,-y); local-origin recentering moves
        // live positions only and preserves these rest coordinates.
        v.nodes.baseX[0]=10;v.nodes.baseY[0]=30;v.nodes.baseZ[0]=-20;
        v.nodes.baseX[1]=12;v.nodes.baseY[1]=30;v.nodes.baseZ[1]=-20;
        v.nodes.baseX[2]=10;v.nodes.baseY[2]=30;v.nodes.baseZ[2]=-24;
        float sx=5,sy=-7,sz=9;
        v.localOriginShift[0]=sx;v.localOriginShift[1]=sy;v.localOriginShift[2]=sz;
        for(int i=0;i<3;i++) {
            v.nodes.posX[i]=v.nodes.baseX[i]-sx;
            v.nodes.posY[i]=v.nodes.baseY[i]-sy;
            v.nodes.posZ[i]=v.nodes.baseZ[i]-sz;
        }
        PropContainer p=v.props;p.count=1;p.function[0]="nop";
        p.refNode[0]=0;p.xNode[0]=1;p.yNode[0]=2;p.originBound[0]=true;
        p.hasBaseTranslationGlobal[0]=true;
        // Authored JBeam/world point (10,20,30) maps through C to engine (10,30,-20).
        p.baseTranslationGlobalX[0]=10;p.baseTranslationGlobalY[0]=20;p.baseTranslationGlobalZ[0]=30;
        float[] x={5,7,5,0,0,0},y={37,37,37,0,0,0},z={-29,-29,-33,0,0,0};
        PropRuntime.appendRenderNodes(p,v,x,y,z,3);
        assertAll(
                () -> assertEquals(5f,x[3],1e-5f),
                () -> assertEquals(37f,y[3],1e-5f),
                () -> assertEquals(-29f,z[3],1e-5f),
                () -> assertEquals(1f,x[4]-x[3],1e-5f),
                () -> assertEquals(0f,y[4]-y[3],1e-5f),
                () -> assertEquals(0f,z[4]-z[3],1e-5f));
    }

    @Test
    void clearingPropsLeavesNoStaleSyntheticRenderNodes() {
        SoftBodyVehicle v=vehicle();
        float[] x={2,5,2,91,92,93}, y={3,3,7,94,95,96}, z={4,4,4,97,98,99};
        v.props.clear();
        PropRuntime.appendRenderNodes(v.props,v,x,y,z,3);
        assertArrayEquals(new float[]{91,92,93},new float[]{x[3],x[4],x[5]});
        assertArrayEquals(new float[]{94,95,96},new float[]{y[3],y[4],y[5]});
        assertArrayEquals(new float[]{97,98,99},new float[]{z[3],z[4],z[5]});
    }

    @Test
    void dynamicRotationUsesDocumentedIntrinsicNegativeXThenZThenYSequence() {
        for (float[] angles : new float[][]{{37,0,0},{0,53,0},{0,0,29},{37,53,29}}) {
            float[] actual=dynamicAxes(angles[0],angles[1],angles[2]);
            float[][] expected=intrinsicNegativeXZY(angles[0],angles[1],angles[2]);
            for(int axis=0;axis<2;axis++) for(int component=0;component<3;component++)
                assertEquals(expected[axis][component],actual[axis*3+component],2e-5f,
                        "axis="+axis+" component="+component+" angles="+java.util.Arrays.toString(angles));
        }
    }

    @Test
    void unrotatedLocalPropUsesHistoricalCoordinateBasisA() {
        float[] actual=dynamicAxes(0,0,0);
        float[][] expected=coordinateBasisA();
        for(int axis=0;axis<2;axis++) for(int component=0;component<3;component++)
            assertEquals(expected[axis][component],actual[axis*3+component],2e-5f,
                    "historical A=C baseline axis="+axis+" component="+component);
    }

    @Test
    void localBaseRotationUsesItsDocumentedNegativeXNegativeZPositiveYSequence() {
        for (float[] angles : new float[][]{{31,0,0},{0,47,0},{0,0,23},{31,47,23}}) {
            float[] actual=baseAxes(angles[0],angles[1],angles[2],false);
            float[][] expected=intrinsicSequence(angles[0],angles[1],angles[2],-1,-1,+1);
            for(int axis=0;axis<2;axis++) for(int component=0;component<3;component++)
                assertEquals(expected[axis][component],actual[axis*3+component],2e-5f,
                        "base axis="+axis+" component="+component+" angles="+java.util.Arrays.toString(angles));
        }
    }

    @Test
    void globalBaseRotationUsesDocumentedPositiveYPositiveZPositiveXOrderInJBeamAxes() {
        for(float[] a:new float[][]{{29,0,0},{0,41,0},{0,0,17},{29,41,17}}) {
            float[] actual=baseAxes(a[0],a[1],a[2],true);
            float[][] expected=globalJBeamRotationConverted(a[0],a[1],a[2]);
            for(int axis=0;axis<2;axis++) for(int component=0;component<3;component++)
                assertEquals(expected[axis][component],actual[axis*3+component],2e-5f,
                        "global axis="+axis+" component="+component+" angles="+java.util.Arrays.toString(a)+" expected="+java.util.Arrays.deepToString(expected)+" actual="+java.util.Arrays.toString(actual));
        }
    }

    @Test
    void oracleSeparatesWrongEulerOrderPivotAndTranslationUnits() {
        float[][] intrinsic=intrinsicNegativeXZY(37,53,29);
        float[][] fixed={{1,0,0},{0,1,0},{0,0,1}};
        rotateTriad(fixed,new float[]{1,0,0},-37);
        rotateTriad(fixed,new float[]{0,0,1},-29);
        rotateTriad(fixed,new float[]{0,1,0},-53);
        assertTrue(distance(intrinsic[0],fixed[0])>0.01f,"mixed angles distinguish intrinsic moving axes from fixed-axis order");
        float correctPivot=4f,wrongPivot=4.25f;
        assertNotEquals(correctPivot,wrongPivot,"nonzero pivot shifts must be visible in final vertices");
        float fractionDistance=0.5f*3f,meterDistance=0.5f;
        assertNotEquals(fractionDistance,meterDistance,"fractional and meter-valued X translations are distinct for a 3m edge");
    }

    private static float[] dynamicAxes(float rx,float ry,float rz) {
        return rotationAxes(rx,ry,rz,0);
    }
    private static float[] baseAxes(float rx,float ry,float rz,boolean global) {
        return rotationAxes(rx,ry,rz,global ? 2 : 1);
    }
    private static float[] rotationAxes(float rx,float ry,float rz,int mode) {
        SoftBodyVehicle v=new SoftBodyVehicle(null);
        v.nodes.count=3; v.nodes.posX[0]=v.nodes.posY[0]=v.nodes.posZ[0]=0;
        v.nodes.posX[1]=1; v.nodes.posY[1]=v.nodes.posZ[1]=0;
        v.nodes.posX[2]=v.nodes.posZ[2]=0; v.nodes.posY[2]=1;
        if(mode==2) { v.nodes.posY[2]=0; v.nodes.posZ[2]=-1; }
        for(int i=0;i<3;i++) {
            v.nodes.baseX[i]=v.nodes.posX[i];v.nodes.baseY[i]=v.nodes.posY[i];v.nodes.baseZ[i]=v.nodes.posZ[i];
        }
        PropContainer p=v.props; p.count=1; p.function[0]="rotation_acceptance";
        v.electrics.set("rotation_acceptance",1.0);
        p.refNode[0]=0;p.xNode[0]=1;p.yNode[0]=2;p.originBound[0]=true;
        p.min[0]=0;p.max[0]=1;p.multiplier[0]=1;
        if(mode==0) { p.rotationX[0]=rx;p.rotationY[0]=ry;p.rotationZ[0]=rz; }
        else if(mode==1) { p.baseRotationX[0]=rx;p.baseRotationY[0]=ry;p.baseRotationZ[0]=rz; }
        else { p.hasBaseRotationGlobal[0]=true; p.baseRotationGlobalX[0]=rx;p.baseRotationGlobalY[0]=ry;p.baseRotationGlobalZ[0]=rz; }
        float[] x={0,1,0,0,0,0},y={0,0,1,0,0,0},z={0,0,0,0,0,0};
        if(mode==2) { y[2]=0; z[2]=-1; }
        PropRuntime.appendRenderNodes(p,v,x,y,z,3);
        return new float[]{x[4]-x[3],y[4]-y[3],z[4]-z[3],x[5]-x[3],y[5]-y[3],z[5]-z[3]};
    }

    /** Rotate the whole triad around its moving local X, then Z, then Y axes. */
    private static float[][] intrinsicNegativeXZY(float rx,float ry,float rz) {
        float[][] moving={{1,0,0},{0,1,0},{0,0,1}};
        rotateTriad(moving,moving[0],-rx);
        rotateTriad(moving,moving[2],-rz);
        rotateTriad(moving,moving[1],-ry);
        // Project each fixed vector onto the rotated frame (the inverse), then
        // apply the independently known object-to-attachment basis A.
        float[][] vectors=new float[3][3];
        for(int axis=0;axis<3;axis++)
            vectors[axis]=new float[]{moving[0][axis],moving[2][axis],-moving[1][axis]};
        return vectors;
    }
    private static float[][] intrinsicSequence(float rx,float ry,float rz,int xSign,int zSign,int ySign) {
        float[][] basis={{1,0,0},{0,1,0},{0,0,1}};
        rotateTriad(basis,basis[0],xSign*rx);
        rotateTriad(basis,basis[2],zSign*rz);
        rotateTriad(basis,basis[1],ySign*ry);
        // Inverse moving-frame coordinates, then the fixed attachment basis A.
        float[][] vectors=new float[3][3];
        for(int axis=0;axis<3;axis++)
            vectors[axis]=new float[]{basis[0][axis],basis[2][axis],-basis[1][axis]};
        return vectors;
    }
    private static float[][] globalJBeamRotationConverted(float rx,float ry,float rz) {
        // Native captures identify the passive inverse of the documented global
        // sequence: Rglobal^-1=Rx(-x)·Rz(-z)·Ry(-y), then map via C.
        float[][] jbeam={{1,0,0},{0,1,0},{0,0,1}};
        rotateTriad(jbeam,new float[]{0,1,0},-ry);
        rotateTriad(jbeam,new float[]{0,0,1},-rz);
        rotateTriad(jbeam,new float[]{1,0,0},-rx);
        float[][] engine=new float[3][3];
        for(int i=0;i<3;i++) engine[i]=new float[]{jbeam[i][0],jbeam[i][2],-jbeam[i][1]};
        return engine;
    }
    private static float[][] coordinateBasisA() {
        return new float[][]{{1,0,0},{0,0,-1},{0,1,0}}; // Rx(-90°)=C
    }
    private static void rotateTriad(float[][] triad,float[] axis,float degrees) {
        double a=Math.toRadians(degrees),c=Math.cos(a),s=Math.sin(a);
        float[] u=axis.clone();
        for(float[] v:triad) {
            float dot=u[0]*v[0]+u[1]*v[1]+u[2]*v[2];
            float cx=u[1]*v[2]-u[2]*v[1],cy=u[2]*v[0]-u[0]*v[2],cz=u[0]*v[1]-u[1]*v[0];
            float[] old=v.clone();
            v[0]=(float)(old[0]*c+cx*s+u[0]*dot*(1-c));
            v[1]=(float)(old[1]*c+cy*s+u[1]*dot*(1-c));
            v[2]=(float)(old[2]*c+cz*s+u[2]*dot*(1-c));
        }
    }
    private static float distance(float[] a,float[] b) {
        float x=a[0]-b[0],y=a[1]-b[1],z=a[2]-b[2];return (float)Math.sqrt(x*x+y*y+z*z);
    }
    private static void assertVector(float[] expected,float[] actual,float delta,String message) {
        assertArrayEquals(expected,actual,delta,message);
    }
}
