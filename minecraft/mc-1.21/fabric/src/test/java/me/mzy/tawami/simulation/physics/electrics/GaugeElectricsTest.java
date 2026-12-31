package me.mzy.tawami.simulation.physics.electrics;

import me.mzy.tawami.simulation.physics.PropContainer;
import me.mzy.tawami.simulation.physics.PropRuntime;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotEquals;

class GaugeElectricsTest {
    @Test
    void emptyPowertrainPublishesFiniteGaugeSignalsAndMirrorsDriverInputs() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        vehicle.electrics.set(ElectricSignals.BRAKE_INPUT, 0.65);
        vehicle.electrics.set(ElectricSignals.PARKING_BRAKE_INPUT, 1.0);

        vehicle.powertrain.publishGaugeElectrics();

        assertEquals(0.0, vehicle.electrics.get(ElectricSignals.RPM));
        assertEquals(0.0, vehicle.electrics.get(ElectricSignals.WHEEL_SPEED));
        assertEquals(0.0, vehicle.electrics.get(ElectricSignals.AIR_SPEED));
        assertEquals(0.0, vehicle.electrics.get(ElectricSignals.THROTTLE));
        assertEquals(0.65, vehicle.electrics.get(ElectricSignals.BRAKE), 1e-6);
        assertEquals(1.0, vehicle.electrics.get(ElectricSignals.PARKING_BRAKE), 1e-6);
        assertEquals(0.0, vehicle.electrics.get(ElectricSignals.BOOST));
        assertEquals(0.0, vehicle.electrics.get(ElectricSignals.TURBO));
    }

    @Test
    void publishedRpmSignalDrivesMechanicalNeedleProp() {
        SoftBodyVehicle vehicle = new SoftBodyVehicle(null);
        vehicle.nodes.count = 3;
        vehicle.nodes.posX[0] = 0; vehicle.nodes.posY[0] = 0; vehicle.nodes.posZ[0] = 0;
        vehicle.nodes.posX[1] = 1; vehicle.nodes.posY[1] = 0; vehicle.nodes.posZ[1] = 0;
        vehicle.nodes.posX[2] = 0; vehicle.nodes.posY[2] = 1; vehicle.nodes.posZ[2] = 0;
        for (int i = 0; i < 3; i++) {
            vehicle.nodes.baseX[i] = vehicle.nodes.posX[i];
            vehicle.nodes.baseY[i] = vehicle.nodes.posY[i];
            vehicle.nodes.baseZ[i] = vehicle.nodes.posZ[i];
        }
        PropContainer props = vehicle.props;
        props.count = 1;
        props.function[0] = ElectricSignals.RPM;
        props.refNode[0] = 0;
        props.xNode[0] = 1;
        props.yNode[0] = 2;
        props.originBound[0] = true;
        props.min[0] = 0;
        props.max[0] = 8000;
        props.multiplier[0] = 1;
        props.rotationZ[0] = 0.03f;

        float[] x0 = {0, 1, 0, 0, 0, 0}, y0 = {0, 0, 1, 0, 0, 0}, z0 = {0, 0, 0, 0, 0, 0};
        vehicle.electrics.set(ElectricSignals.RPM, 0.0);
        PropRuntime.appendRenderNodes(props, vehicle, x0, y0, z0, 3);

        float[] x1 = {0, 1, 0, 0, 0, 0}, y1 = {0, 0, 1, 0, 0, 0}, z1 = {0, 0, 0, 0, 0, 0};
        vehicle.electrics.set(ElectricSignals.RPM, 4000.0);
        PropRuntime.appendRenderNodes(props, vehicle, x1, y1, z1, 3);

        assertNotEquals(x0[4], x1[4], 1e-3f, "needle X-axis endpoint should rotate when rpm changes");
    }
}
