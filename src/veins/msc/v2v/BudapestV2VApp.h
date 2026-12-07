#pragma once

#include "veins/modules/application/traci/TraCIDemo11p.h"

#include <map>
#include <string>

namespace veins {

class VEINS_API BudapestV2VApp : public TraCIDemo11p {
public:
    void initialize(int stage) override;
    void finish() override;

protected:
    void onWSM(BaseFrame1609_4* frame) override;
    void handlePositionUpdate(cObject* obj) override;

private:
    struct QueueReport {
        simtime_t lastUpdate;
        double stoppedSeconds;
    };

    using SenderReports = std::map<std::string, QueueReport>;
    using LaneReports = std::map<std::string, SenderReports>;

    void sendQueueReport(
        const std::string& roadId,
        const std::string& laneId,
        double stoppedSeconds,
        const std::string& state);

    void reevaluateRoute();

    int warningsSent = 0;
    int warningsReceived = 0;
    unsigned long warningSequence = 0;

    simtime_t lastRouteCheck = SIMTIME_ZERO;
    simtime_t lastValidReportAt = SIMTIME_ZERO;
    simtime_t lastReportAt = SIMTIME_ZERO;
    bool hasValidV2VReport = false;

    bool reportingStopped = false;
    std::string reportedRoadId;
    std::string reportedLaneId;

    std::map<std::string, LaneReports> queueReports;
    std::map<std::string, simtime_t> relayedReports;
};

} // namespace veins
