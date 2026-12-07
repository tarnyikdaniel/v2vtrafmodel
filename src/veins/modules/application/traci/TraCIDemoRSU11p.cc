//
// Copyright (C) 2016 David Eckhoff <david.eckhoff@fau.de>
//
// Documentation for these modules is at http://veins.car2x.org/
//
// SPDX-License-Identifier: GPL-2.0-or-later
//
// This program is free software; you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation; either version 2 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program; if not, write to the Free Software
// Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA  02111-1307  USA
//

#include "veins/modules/application/traci/TraCIDemoRSU11p.h"

#include "veins/modules/application/traci/TraCIDemo11pMessage_m.h"

#include <sstream>
#include <vector>

using namespace veins;

Define_Module(veins::TraCIDemoRSU11p);

void TraCIDemoRSU11p::initialize(int stage)
{
    DemoBaseApplLayer::initialize(stage);
    if (stage == 0) aggregateTimer = new cMessage("aggregateTimer");
    if (stage == 1) scheduleAt(simTime() + 1, aggregateTimer);
}

void TraCIDemoRSU11p::onWSA(DemoServiceAdvertisment* wsa)
{
    // if this RSU receives a WSA for service 42, it will tune to the chan
    if (wsa->getPsid() == 42) {
        mac->changeServiceChannel(static_cast<Channel>(wsa->getTargetChannel()));
    }
}

void TraCIDemoRSU11p::onWSM(BaseFrame1609_4* frame)
{
    TraCIDemo11pMessage* wsm = check_and_cast<TraCIDemo11pMessage*>(frame);
    std::istringstream input(wsm->getDemoData());
    std::vector<std::string> f;
    std::string part;
    while (std::getline(input, part, '|')) f.push_back(part);
    if (f.size() != 6 || (f[5] != "STOP" && f[5] != "CLEAR")) return;
    double wait = 0;
    std::istringstream waitInput(f[4]);
    if (!(waitInput >> wait)) return;
    if (f[5] == "STOP") queueReports[f[0]][f[1]][f[2]] = {simTime(), wait};
    else {
        auto r = queueReports.find(f[0]);
        if (r != queueReports.end()) {
            auto l = r->second.find(f[1]);
            if (l != r->second.end()) {
                l->second.erase(f[2]);
                if (l->second.empty()) r->second.erase(l);
            }
            if (r->second.empty()) queueReports.erase(r);
        }
    }
}

void TraCIDemoRSU11p::handleSelfMsg(cMessage* msg)
{
    if (msg != aggregateTimer) {
        DemoBaseApplLayer::handleSelfMsg(msg);
        return;
    }
    const simtime_t lifetime = 8;
    std::ostringstream data;
    data << "AGG|";
    bool first = true;
    for (auto r = queueReports.begin(); r != queueReports.end();) {
        for (auto l = r->second.begin(); l != r->second.end();) {
            for (auto s = l->second.begin(); s != l->second.end();) {
                if (simTime() - s->second.updated > lifetime) s = l->second.erase(s);
                else ++s;
            }
            if (l->second.empty()) { l = r->second.erase(l); continue; }
            double sum = 0;
            for (const auto& s : l->second) sum += s.second.waitSeconds;
            if (!first) data << ';';
            first = false;
            data << r->first << ',' << l->first << ',' << l->second.size() << ','
                 << (sum / l->second.size());
            ++l;
        }
        if (r->second.empty()) r = queueReports.erase(r); else ++r;
    }
    auto* out = new TraCIDemo11pMessage("RSU aggregated traffic state");
    populateWSM(out);
    out->setDemoData(data.str().c_str());
    sendDown(out);
    scheduleAt(simTime() + 1, aggregateTimer);
}
