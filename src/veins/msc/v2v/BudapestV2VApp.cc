#include "veins/msc/v2v/BudapestV2VApp.h"

#include "veins/modules/application/traci/TraCIDemo11pMessage_m.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <list>
#include <sstream>
#include <vector>

using namespace veins;

Define_Module(veins::BudapestV2VApp);

void BudapestV2VApp::initialize(int stage)
{
    TraCIDemo11p::initialize(stage);

    if (stage == 0) {
        warningsSent = 0;
        warningsReceived = 0;
        warningSequence = 0;
        lastRouteCheck = simTime();
        lastValidReportAt = SIMTIME_ZERO;
        hasValidV2VReport = false;
        lastReportAt = simTime() - simtime_t(1);
        reportingStopped = false;
        reportedRoadId.clear();
        reportedLaneId.clear();
        queueReports.clear();
        relayedReports.clear();
    }
}

void BudapestV2VApp::sendQueueReport(
    const std::string& roadId,
    const std::string& laneId,
    double stoppedSeconds,
    const std::string& state)
{
    if (roadId.empty() || laneId.empty()) {
        return;
    }

    ++warningSequence;
    ++warningsSent;

    // Format: road|lane|original sender|sequence|wait seconds|STOP/CLEAR
    std::ostringstream data;
    data << roadId << '|'
         << laneId << '|'
         << static_cast<unsigned long long>(myId) << '|'
         << warningSequence << '|'
         << std::fixed << std::setprecision(1) << stoppedSeconds << '|'
         << state;

    const std::string payload = data.str();

    auto* warning = new TraCIDemo11pMessage("V2V queue status");
    populateWSM(warning);
    warning->setDemoData(payload.c_str());

    EV_WARN << "[V2V_TX] " << myId
            << " sends " << state
            << " for " << roadId << ", lane " << laneId
            << ", stopped " << stoppedSeconds << "s" << endl;

    sendDown(warning);
}

void BudapestV2VApp::handlePositionUpdate(cObject* obj)
{
    DemoBaseApplLayer::handlePositionUpdate(obj);

    // V2V reports arm route evaluation; SUMO travel times alone never trigger it.
    if (hasValidV2VReport &&
            simTime() - lastValidReportAt <= simtime_t(8) &&
            simTime() - lastRouteCheck >= simtime_t(1)) {
        reevaluateRoute();
        lastRouteCheck = simTime();
    }

    const double stoppedSpeed =
        par("stoppedSpeedThreshold").doubleValue();
    const simtime_t jamThreshold =
        par("jamThreshold").doubleValue();

    const std::string roadId = mobility->getRoadId();
    const std::string laneId = traciVehicle->getLaneId();

    if (mobility->getSpeed() >= stoppedSpeed) {
        // Tell nearby and relaying vehicles as soon as this lane clears.
        if (reportingStopped) {
            sendQueueReport(
                reportedRoadId,
                reportedLaneId,
                0.0,
                "CLEAR");

            reportingStopped = false;
            reportedRoadId.clear();
            reportedLaneId.clear();
        }

        lastDroveAt = simTime();
        return;
    }

    const simtime_t stoppedFor = simTime() - lastDroveAt;

    if (roadId.empty() || roadId[0] == ':' ||
            laneId.empty() || laneId[0] == ':') {
        return;
    }

    // If a stopped vehicle changes lane, clear its old lane report.
    if (reportingStopped &&
            (roadId != reportedRoadId || laneId != reportedLaneId)) {
        sendQueueReport(
            reportedRoadId,
            reportedLaneId,
            0.0,
            "CLEAR");

        reportingStopped = false;
        reportedRoadId.clear();
        reportedLaneId.clear();
    }

    if (stoppedFor < jamThreshold) {
        return;
    }

    // Refresh STOP reports every second while the vehicle remains stopped.
    if (!reportingStopped ||
            simTime() - lastReportAt >= simtime_t(3)) {
        reportingStopped = true;
        reportedRoadId = roadId;
        reportedLaneId = laneId;
        lastReportAt = simTime();

        findHost()->getDisplayString().setTagArg("i", 1, "red");

        sendQueueReport(
            roadId,
            laneId,
            stoppedFor.dbl(),
            "STOP");
    }
}

void BudapestV2VApp::reevaluateRoute()
{
    const std::string currentRoad = mobility->getRoadId();

    // Make the decision only at the requested point, immediately before
    // the two candidate routes split.
    if (currentRoad != "410658496#0") {
        return;
    }

    // Keep these edge lists in sync with auto_routes.rou.xml.
    const std::vector<std::string> mainRoute = {
        "170213369", "599334734", "599334729", "599334746",
        "599334747", "599334748", "24301648", "170104276",
        "410658496#0", "360177728", "360177727#0", "410658487",
        "529164249", "363390392#0", "410658492", "334713314",
        "334713313#1", "170104270"
    };

    const std::vector<std::string> alternativeRoute = {
        "170213369", "599334734", "599334729", "599334746",
        "599334747", "599334748", "24301648", "170104276",
        "410658496#0", "410658493", "529164249", "363390392#0",
        "410658492", "334713314", "334713313#1", "170104270"
    };

    const auto plannedRoads = traciVehicle->getPlannedRoadIds();

    const bool currentlyOnMain =
        std::find(plannedRoads.begin(), plannedRoads.end(), "360177728")
        != plannedRoads.end();

    const bool currentlyOnAlternative =
        std::find(plannedRoads.begin(), plannedRoads.end(), "410658493")
        != plannedRoads.end();

    if (currentlyOnMain == currentlyOnAlternative) {
        return;
    }

    const auto mainPosition =
        std::find(mainRoute.begin(), mainRoute.end(), currentRoad);

    const auto alternativePosition =
        std::find(alternativeRoute.begin(), alternativeRoute.end(), currentRoad);

    if (mainPosition == mainRoute.end() ||
            alternativePosition == alternativeRoute.end()) {
        return;
    }

    const std::list<std::string> mainRemaining(
        mainPosition, mainRoute.end());

    const std::list<std::string> alternativeRemaining(
        alternativePosition, alternativeRoute.end());

    auto* commandInterface = mobility->getCommandInterface();

    // Cache the lane list once for the simulation.
    static bool laneMapInitialized = false;
    static std::map<std::string, std::vector<std::string>> lanesByRoad;

    if (!laneMapInitialized) {
        for (const auto& laneId : commandInterface->getLaneIds()) {
            const std::string roadId =
                commandInterface->lane(laneId).getRoadId();

            if (!roadId.empty() && roadId[0] != ':') {
                lanesByRoad[roadId].push_back(laneId);
            }
        }

        laneMapInitialized = true;
    }

    // CLEAR messages remove reports immediately. This timeout covers lost
    // messages and vehicles that disappear before sending CLEAR.
    const simtime_t reportLifetime = simtime_t(8);

    for (auto roadIt = queueReports.begin();
            roadIt != queueReports.end();) {
        auto& lanes = roadIt->second;

        for (auto laneIt = lanes.begin(); laneIt != lanes.end();) {
            auto& senders = laneIt->second;

            for (auto senderIt = senders.begin();
                    senderIt != senders.end();) {
                if (simTime() - senderIt->second.lastUpdate > reportLifetime) {
                    senderIt = senders.erase(senderIt);
                }
                else {
                    ++senderIt;
                }
            }

            if (senders.empty()) {
                laneIt = lanes.erase(laneIt);
            }
            else {
                ++laneIt;
            }
        }

        if (lanes.empty()) {
            roadIt = queueReports.erase(roadIt);
        }
        else {
            ++roadIt;
        }
    }

    auto estimateTravelTime =
        [this, commandInterface](
            const std::list<std::string>& roads) {
            double total = 0.0;

            for (const auto& roadId : roads) {
                const auto laneIt = lanesByRoad.find(roadId);
                if (laneIt == lanesByRoad.end() || laneIt->second.empty()) {
                    return std::numeric_limits<double>::infinity();
                }

                // Recheck lane permissions dynamically: SUMO may close lanes
                // for a time interval while the simulation is running.
                std::vector<std::string> openLanes;
                for (const auto& laneId : laneIt->second) {
                    auto lane = commandInterface->lane(laneId);
                    const auto allowed = lane.getAllowed();
                    const auto disallowed = lane.getDisallowed();

                    const bool passengerAllowed = allowed.empty()
                        ? std::find(disallowed.begin(), disallowed.end(), "passenger")
                            == disallowed.end()
                        : std::find(allowed.begin(), allowed.end(), "passenger")
                            != allowed.end();

                    if (passengerAllowed) {
                        openLanes.push_back(laneId);
                    }
                }

                // No passenger lane is open on this directed road.
                if (openLanes.empty()) {
                    return std::numeric_limits<double>::infinity();
                }

                double edgeTime =
                    commandInterface->road(roadId).getCurrentTravelTime();

                // Use free-flow time if SUMO has no usable edge-time sample.
                if (!std::isfinite(edgeTime) || edgeTime <= 0.0) {
                    double freeFlowSum = 0.0;
                    int openLaneCount = 0;

                    for (const auto& laneId : openLanes) {
                        auto lane = commandInterface->lane(laneId);
                        const double speed = lane.getMaxSpeed();
                        const double length = lane.getLength();

                        if (speed > 0.0 && length > 0.0) {
                            freeFlowSum += length / speed;
                            ++openLaneCount;
                        }
                    }

                    if (openLaneCount == 0) {
                        return std::numeric_limits<double>::infinity();
                    }

                    edgeTime = freeFlowSum / openLaneCount;
                }

                // Add queue delays only from lanes still open to passenger cars.
                // A closure on one lane is spread over the remaining open lanes;
                // a full directional closure was handled above.
                double laneDelaySum = 0.0;
                const auto roadReports = queueReports.find(roadId);

                if (roadReports != queueReports.end()) {
                    for (const auto& laneId : openLanes) {
                        const auto laneReports = roadReports->second.find(laneId);
                        if (laneReports == roadReports->second.end()) {
                            continue;
                        }

                        double waitSum = 0.0;
                        int vehicleCount = 0;

                        for (const auto& senderEntry : laneReports->second) {
                            waitSum += senderEntry.second.stoppedSeconds;
                            ++vehicleCount;
                        }

                        if (vehicleCount > 0) {
                            laneDelaySum += waitSum / vehicleCount;
                        }
                    }
                }

                total += edgeTime +
                        laneDelaySum / static_cast<double>(openLanes.size());
            }

            return total;
        };

    const double mainTime = estimateTravelTime(mainRemaining);
    const double alternativeTime =
        estimateTravelTime(alternativeRemaining);

    if (!std::isfinite(mainTime) &&
            !std::isfinite(alternativeTime)) {
        return;
    }

    // Prefer main when the routes are nearly tied. A fully closed route has
    // infinite cost and immediately yields to any usable alternative.
    constexpr double switchMarginSeconds = 1.0;

    const bool switchToAlternative =
        currentlyOnMain &&
        std::isfinite(alternativeTime) &&
        (!std::isfinite(mainTime) ||
            alternativeTime + switchMarginSeconds < mainTime);

    const bool switchToMain =
        currentlyOnAlternative &&
        std::isfinite(mainTime) &&
        (!std::isfinite(alternativeTime) ||
            mainTime <= alternativeTime + switchMarginSeconds);

    if (!switchToAlternative && !switchToMain) {
        return;
    }

    const std::list<std::string>& targetRoute =
        switchToAlternative ? alternativeRemaining : mainRemaining;

    if (traciVehicle->changeVehicleRoute(targetRoute)) {
        EV_WARN << "[ROUTE_OPT] " << myId
                << (switchToAlternative
                        ? " switches from main to alternative"
                        : " switches from alternative to main")
                << "; main ETA=" << mainTime
                << "s, alternative ETA=" << alternativeTime << "s"
                << endl;
    }
}

void BudapestV2VApp::onWSM(BaseFrame1609_4* frame)
{
    auto* warning = check_and_cast<TraCIDemo11pMessage*>(frame);
    ++warningsReceived;

    const std::string data = warning->getDemoData();
    std::vector<std::string> fields;
    std::istringstream input(data);
    std::string field;

    while (std::getline(input, field, '|')) {
        fields.push_back(field);
    }

    bool validReport = false;
    if (fields.size() == 6) {
        double stoppedSeconds = 0.0;
        std::istringstream waitInput(fields[4]);

        if (waitInput >> stoppedSeconds &&
                !fields[0].empty() && fields[0][0] != ':' &&
                !fields[1].empty() && fields[1][0] != ':' &&
                !fields[2].empty() && !fields[3].empty() &&
                (fields[5] == "STOP" || fields[5] == "CLEAR")) {
            if (fields[5] == "STOP") {
                queueReports[fields[0]][fields[1]][fields[2]] =
                    QueueReport{simTime(), stoppedSeconds};
            }
            else {
                auto roadIt = queueReports.find(fields[0]);
                if (roadIt != queueReports.end()) {
                    auto laneIt = roadIt->second.find(fields[1]);
                    if (laneIt != roadIt->second.end()) {
                        laneIt->second.erase(fields[2]);
                        if (laneIt->second.empty()) {
                            roadIt->second.erase(laneIt);
                        }
                        if (roadIt->second.empty()) {
                            queueReports.erase(roadIt);
                        }
                    }
                }
            }

            validReport = true;
            hasValidV2VReport = true;
            lastValidReportAt = simTime();
            const std::string reportKey = fields[2] + "|" + fields[3];

            for (auto it = relayedReports.begin();
                    it != relayedReports.end();) {
                if (simTime() - it->second > simtime_t(30)) {
                    it = relayedReports.erase(it);
                }
                else {
                    ++it;
                }
            }

            if (relayedReports.insert({reportKey, simTime()}).second) {
                warning->setSenderAddress(myId);
                warning->setSerial(3);
                scheduleAt(simTime() + uniform(0.01, 0.2), warning->dup());
            }
        }
    }

    if (validReport) {
        // Use the received report now, and keep it eligible until it expires.
        reevaluateRoute();
        lastRouteCheck = simTime();
    }

    findHost()->getDisplayString().setTagArg(
        "i", 1, validReport ? "green" : "yellow");

    EV_WARN << "[V2V_RX] " << myId
            << (validReport
                    ? " received and processed a queue status"
                    : " received an invalid queue status")
            << endl;
}

void BudapestV2VApp::finish()
{
    recordScalar("v2vWarningsSent", warningsSent);
    recordScalar("v2vWarningsReceived", warningsReceived);
    TraCIDemo11p::finish();
}




