package org.car2x.veins.msc.v2v;

import org.car2x.veins.modules.application.traci.TraCIDemo11p;

simple BudapestV2VApp extends TraCIDemo11p
{
    parameters:
        double jamThreshold @unit(s) = default(10s);
        double stoppedSpeedThreshold @unit(mps) = default(1mps);
        @class(veins::BudapestV2VApp);
}
