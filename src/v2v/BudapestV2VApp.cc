#include "msc/v2v/BudapestV2VApp.h"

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

    // Formátum: útszakasz|sáv|küldő|sorszám|várakozás|STOP/CLEAR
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

    // Másodpercenként ellenőrizzük, hogy az elágazásnál melyik út gyorsabb.
    if (simTime() - lastRouteCheck >= simtime_t(1)) {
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
        // Elinduláskor azonnal jelezzük, hogy ez a sáv felszabadult.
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

    // Ha álló helyzetben sávot váltott, a régi sávot felszabadultnak jelenti.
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

    // Az álló jármű másodpercenként frissíti a torlódási jelentését.
    if (!reportingStopped ||
            simTime() - lastReportAt >= simtime_t(1)) {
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

    // A döntés csak az elágazás előtti utolsó közös szakaszon történjen.
    if (currentRoad != "170104276") {
        return;
    }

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

    // A CLEAR üzenet azonnal töröl; ez a lejárat az elveszett üzenetek ellen van.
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
        [this, commandInterface, &lanesByRoad](
            const std::list<std::string>& roads) {
            double total = 0.0;

            for (const auto& roadId : roads) {
                double edgeTime =
                    commandInterface->road(roadId).getCurrentTravelTime();

                if (!std::isfinite(edgeTime) || edgeTime <= 0.0) {
                    double freeFlowSum = 0.0;
                    int laneCount = 0;

                    const auto laneIt = lanesByRoad.find(roadId);
                    if (laneIt != lanesByRoad.end()) {
                        for (const auto& laneId : laneIt->second) {
                            const auto lane =
                                commandInterface->lane(laneId);
                            const double speed = lane.getMaxSpeed();
                            const double length = lane.getLength();

                            if (speed > 0.0 && length > 0.0) {
                                freeFlowSum += length / speed;
                                ++laneCount;
                            }
                        }
                    }

                    if (laneCount == 0) {
                        return std::numeric_limits<double>::infinity();
                    }

                    edgeTime = freeFlowSum / laneCount;
                }

                // Az egy sávon álló sor csak az egész útszakasz
                // sávszámával arányosan növeli a menetidőt.
                double laneDelaySum = 0.0;
                const auto roadReports = queueReports.find(roadId);

                if (roadReports != queueReports.end()) {
                    for (const auto& laneEntry : roadReports->second) {
                        double waitSum = 0.0;
                        int vehicleCount = 0;

                        for (const auto& senderEntry : laneEntry.second) {
                            waitSum += senderEntry.second.stoppedSeconds;
                            ++vehicleCount;
                        }

                        if (vehicleCount > 0) {
                            laneDelaySum += waitSum / vehicleCount;
                        }
                    }
                }

                int laneCount = 1;
                const auto laneIt = lanesByRoad.find(roadId);

                if (laneIt != lanesByRoad.end() &&
                        !laneIt->second.empty()) {
                    laneCount =
                        static_cast<int>(laneIt->second.size());
                }

                total += edgeTime +
                        laneDelaySum / static_cast<double>(laneCount);
            }

            return total;
        };

    const double mainTime = estimateTravelTime(mainRemaining);
    const double alternativeTime =
        estimateTravelTime(alternativeRemaining);

    if (!std::isfinite(mainTime) ||
            !std::isfinite(alternativeTime)) {
        return;
    }

    // Kis különbségnél a main marad az alapút; torlódásnál az alternatív
    // csak akkor nyer, ha legalább 1 másodperccel gyorsabb.
    constexpr double switchMarginSeconds = 1.0;

    const bool switchToAlternative =
        currentlyOnMain &&
        alternativeTime + switchMarginSeconds < mainTime;

    const bool switchToMain =
        currentlyOnAlternative &&
        mainTime <= alternativeTime + switchMarginSeconds;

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

    // Formátum:
    // útszakasz|sáv|eredeti küldő|sorszám|várakozás|STOP/CLEAR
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
                !fields[2].empty() &&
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

            // Minden egyedi STOP és CLEAR üzenetet csak egyszer továbbítunk.
            if (relayedReports.insert({reportKey, simTime()}).second) {
                warning->setSenderAddress(myId);
                warning->setSerial(3);
                scheduleAt(
                    simTime() + uniform(0.01, 0.2),
                    warning->dup());
            }
        }
    }

    if (validReport) {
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
