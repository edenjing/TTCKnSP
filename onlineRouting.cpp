#include "onlineRouting.h"

// ===================== Block 1 =====================

int gDebugQid = -1;

// ===================== Block 2 =====================
int sumLatestEdgeCost(Graph &g, const vector<int> &pathEdge,
                      int startIdx, int arrivalTime) {
    int curTime = arrivalTime;
    int total = 0;
    for (int i = startIdx; i < (int) pathEdge.size(); ++i) {
        int cost = g.vEdge[pathEdge[i]].costFunction.getY(curTime);
        total += cost;
        curTime += cost;
    }
    return total;
}

vector<SwitchPoint> extractVsFromTopk(const vector<FPResult>& topk, int v_cur, int t_now)
{
    vector<SwitchPoint> Vs;
    if (topk.empty()) return Vs;
    for (auto& fpr : topk)
        if (fpr.path.empty() || fpr.path[0] != v_cur) return Vs;

    const auto& p0 = topk[0].path;
    const auto& e0 = topk[0].pathEdge;
    const auto& t0 = topk[0].vTime;

    std::unordered_set<int> seen;
    for (int j = 1; j < (int)topk.size(); ++j) {
        const auto& pj = topk[j].path;
        int firstDiff = -1;
        for (int i = 0; i < (int)std::min(p0.size(), pj.size()); ++i) {
            if (p0[i] != pj[i]) { firstDiff = i; break; }
        }
        if (firstDiff <= 0) continue;          // 没有分叉或起点就不同
        int nodeID = p0[firstDiff - 1];
        if (seen.count(nodeID)) continue;      // 去重
        seen.insert(nodeID);

        SwitchPoint sp;
        sp.nodeID      = nodeID;
        sp.arrivalTime = t0[firstDiff - 1];
        sp.prefixTime  = sp.arrivalTime - t_now;
        sp.pathNodes.assign(p0.begin(), p0.begin() + firstDiff);
        sp.pathEdges.assign(e0.begin(), e0.begin() + firstDiff - 1);
        sp.pathTimes.assign(t0.begin(), t0.begin() + firstDiff);
        Vs.push_back(sp);
    }
    // cout << "Switch points loaded: " << Vs.size() << endl;

    if (gDebugQid >= 0) cout << "  [extractVs] qid=" << gDebugQid << " Switch points loaded: " << Vs.size() << endl;
    return Vs;
}

// ===================== Block 3 =====================
vector<FPResult> tDkSP(Graph &g, int ID1, int ID2, int t, int k, double threshold) {
    vector<FPResult> result;
    if (ID1 == ID2) return result;

    auto vpOut = g.BackwardTDFCat(ID2, ID1);
    g.allEqual(vpOut);
    FPResult initial = g.getPath(vpOut, t, ID1, ID2);

    if (initial.path.empty() || initial.path.front() != ID1) {
        cout << "[tDkSP] initial path front != ID1: front="
                << (initial.path.empty() ? -1 : initial.path.front())
                << " ID1=" << ID1 << endl;
        return result; // 或修正
    }

    if (initial.path.size() <= 1) return result;

    vector<vector<int> > vvPathCandidate, vvPathCandidateEdge, vvPathCandidateTime;
    vector<vector<pair<int, int> > > vvmArc, vvmPathNodePos;
    vector<int> vDistance, vFather, vPathParent, vPathParentPos, vPathDeviation, vPathDevPrime;
    vector<unordered_set<int> > pResult;
    vector<vector<int> > vvResult;
    vector<int> Results;
    vector<int> vResultID;
    int sim = 0;

    benchmark::pHeap<3, int, int, int> Arc(2 * g.nodeNum);

    vector<int> vPath;
    vector<int> vPathEdge;
    vector<int> vPathTime;
    vPath = initial.path;
    vPathEdge = initial.pathEdge;
    vPathTime = initial.vTime;


    // initial mineID, pID and eID1Pos are set as -1
    g.PathDeviationCost(Arc, -1, -1, vPath, vPathEdge, vPathTime, vpOut, -1);

    int mmArcEdgeID, mmArcReducedLength, mmArcPosition;
    vector<pair<int, int> > mmArc;
    vector<pair<int, int> > mmPos;
    while (!Arc.empty()) {
        Arc.extract_min(mmArcEdgeID, mmArcReducedLength, mmArcPosition);
        mmArc.push_back(make_pair(mmArcEdgeID, mmArcReducedLength));
        mmPos.push_back(make_pair(mmArcEdgeID, mmArcPosition));
    }
    vvmArc.push_back(mmArc);
    vvmPathNodePos.push_back(mmPos);

    //  这边存位置注意原本是反向存fixed part，reverse成了正向存，然后存了正向的的位置，所以这里直接正向存
    benchmark::heap<2, int, int> qPath(g.nodeNum);
    vvPathCandidate.push_back(vPath);
    vvPathCandidateEdge.push_back(vPathEdge);
    vvPathCandidateTime.push_back(vPathTime);

    //    vDistance.push_back(vSPTDistance[ID1]);
    // total travel time of the initial path, from ID1 to ID2
    vDistance.push_back(vPathTime[vPathTime.size() - 1] - vPathTime[0]);

    vFather.push_back(-1);
    // vPathParent.push_back(-1); // deviated from
    // vPathParentPos.push_back(0); // deviated Pos from parent
    // vPathDeviation.push_back(ID1); // deviation node

    //    qPath.update(vvPathCandidate.size()-1, vSPTDistance[ID1]);
    qPath.update(vvPathCandidate.size() - 1, vPathTime[vPathTime.size() - 1] - vPathTime[0]);

    // vector<int> vResultID;
    int topPathID, topPathDistance;
    int oldDistance = -1;
    while ((int) result.size() < k && !qPath.empty()) {
        float addLength = 0;
        // extract_min(): Remove and return the element with the smallest keyword
        qPath.extract_min(topPathID, topPathDistance);
        //        cout << "topPathID: " << topPathID << "\t" << "topPathDistance:" << topPathDistance << endl;

        // if (topPathDistance < oldDistance) {
        //     cout << "Error" << endl;
        // }
        oldDistance = topPathDistance;
        // Loop Test: if there is a loop, don't put it in kResult
        unordered_set<int> us;
        bool bTopLoop = false;
        for (auto &v: vvPathCandidate[topPathID]) {
            if (us.find(v) == us.end())
                us.insert(v);
            else {
                bTopLoop = true;
                break;
            }
        }
        //if (bTopLoop) continue;
        if (!bTopLoop) // if no loop
        {
            // int n = 0;
            if (vvResult.size() == 0) // put the initial shortest path
            {
                vvResult.push_back(vvPathCandidateEdge[topPathID]);
                Results.push_back(topPathDistance);

                // vkPathNode.push_back(vvPathCandidate[topPathID]);
                // vkPathEdge.push_back(vvPathCandidateEdge[topPathID]);
                // vkPathTime.push_back(vvPathCandidateTime[topPathID]);

                FPResult fpr;
                fpr.path = vvPathCandidate[topPathID];
                fpr.pathEdge = vvPathCandidateEdge[topPathID];
                fpr.vTime = vvPathCandidateTime[topPathID];
                result.push_back(fpr);

                vResultID.push_back(topPathID);
                unordered_set<int> pTmp;
                //auto& pTmp = us;
                for (auto ie = vvPathCandidateEdge[topPathID].begin();
                     ie != vvPathCandidateEdge[topPathID].end(); ie++) {
                    pTmp.insert(*ie);
                }
                pResult.push_back(pTmp);
            } else {
                for (int i = 0; i < vResultID.size(); i++) // vResultID: store the pathID of all results
                {
                    //                  countNonAncestor += 1;
                    for (auto ie = vvPathCandidateEdge[topPathID].begin();
                         ie != vvPathCandidateEdge[topPathID].end(); ie++) {
                        // 算的是vvPathCandidateEdge[topPathID]这条path，和pResult[i]这条path的，所有相交的边的length之和
                        if (pResult[i].find(*ie) != pResult[i].end())
                            addLength += g.vEdge[*ie].length;
                    }
                    // kResults里面一直保持着当前的top-k条path，所以每枚举出一条新的path，就要和当前的top-k条path算相似度
                    //Sim 1: Jaccard Similarity
                    //sim = addLength / (kResults[i] + topPathDistance - addLength);

                    //Sim 2: Arithmetic Average
                    //sim = addLength / (2*kResults[i]) + addLength / (2*topPathDistance);

                    //Sim 3: Overlap Ratio Min
                    /*int minLength;
                    if(kResults[i] < topPathDistance)
                        minLength = kResults[i];
                    else
                        minLength = topPathDistance;
                    sim = addLength / minLength;*/

                    //Sim 4: LCSS
                    /*int lcssLength;
                    vector<int> lcssEdge;
                    vector<int> pR;
                    pR.assign(pResult[i].begin(), pResult[i].end()); // convert unordered_set to vector
                    lcssEdge = LCSS(pR, vvPathCandidateEdge[topPathID]);
                    for(auto ie = lcssEdge.begin(); ie != lcssEdge.end(); ie++){
                        lcssLength += vEdge[*ie].length;
                    }
                    int minLength;
                    if(kResults[i] < topPathDistance)
                        minLength = kResults[i];
                    else
                        minLength = topPathDistance;
                    sim = lcssLength / minLength;*/

                    // Sim 5
                    sim = addLength / Results[i];
                    addLength = 0;

                    // if (sim > t)
                    // break;
                }
                // if (sim <= t)
                // {
                // cout << "sim: " << sim << ", topPath:" << topPathID << endl;
                Results.push_back(topPathDistance);
                vvResult.push_back(vvPathCandidateEdge[topPathID]);

                // result.push_back(FPResult[topPathID]);
                // result.push_back(FPResult[topPathID]);
                // result.push_back(FPResult[topPathID]);
                FPResult fpr;
                fpr.path = vvPathCandidate[topPathID];
                fpr.pathEdge = vvPathCandidateEdge[topPathID];
                fpr.vTime = vvPathCandidateTime[topPathID];
                result.push_back(fpr);

                vResultID.push_back(topPathID);

                unordered_set<int> pTmp2;
                for (auto ie = vvPathCandidateEdge[topPathID].begin();
                     ie != vvPathCandidateEdge[topPathID].end(); ie++) {
                    pTmp2.insert(*ie);
                }
                pResult.push_back(pTmp2);
                // }
            }
        }

        vector<int> vTwo;
        vTwo.push_back(topPathID);
        // Find the current top-path class, and its father class
        if (vFather[topPathID] != -1 && !vvmArc[vFather[topPathID]].empty())
            vTwo.push_back(vFather[topPathID]);
        for (auto &pID: vTwo) {
            bool bLoop = true;
            while (bLoop) {
                // No More Candidate from current class
                if (vvmArc[pID].empty()) {
                    vvPathCandidate[pID].clear();
                    vvPathCandidateEdge[pID].clear();
                    vvPathCandidateTime[pID].clear();
                    //                    vmPathNodePos[pID].clear();
                    break;
                }
                int mineID;
                int eReducedLen;
                auto it = vvmArc[pID].begin(); // begin(): edge with minimal deviation cost
                //                mineID = (*it).second; // minimum edge id
                //                countNumber += 1;

                mineID = (*it).first;
                eReducedLen = (*it).second;
                vvmArc[pID].erase(it);

                // eNodeID1 is also the first point from the deviation edge
                int eNodeID1 = g.vEdge[mineID].ID1;
                int eNodeID2 = g.vEdge[mineID].ID2;

                //                    int posID1 = vmPathNodePos[pID][eNodeID1];
                //                    int posID2 = vmPathNodePos[pID][eNodeID2];

                bool bFixedLoop = false;

                auto itp = vvmPathNodePos[pID].begin();
                // eID1Pos is the position of eNodeID1 in vvPathCandidate[pID]
                int eID1Pos = (*itp).second;
                vvmPathNodePos[pID].erase(itp);

                unordered_set<int> sE;
                //auto& sE = us;
                // Check for loops
                //                for (int i = vmPathNodePos[pID][eNodeID1]; i < (int) vvPathCandidate[pID].size(); i++)
                for (int i = eID1Pos; i >= 0; i--) {
                    if (sE.find(vvPathCandidate[pID][i]) == sE.end())
                        sE.insert(vvPathCandidate[pID][i]);
                    else {
                        bFixedLoop = true;
                        break;
                    }
                }

                if (bFixedLoop)
                    continue;

                bLoop = false;
                // vPathDevPrime.push_back(eNodeID2);
                // vPathDeviation.push_back(eNodeID1);
                //                multimap<int, int> mArcTmp;
                vector<pair<int, int> > mmArcTmp;
                vPath.clear();
                vPathEdge.clear();
                vPathTime.clear();

                //                int tpID1 = vvPathCandidateTime[pID][posID1];
                int tpID1 = vvPathCandidateTime[pID][eID1Pos];
                int edgeLength = g.vEdge[mineID].costFunction.getY(tpID1);
                int tpID2 = tpID1 + edgeLength;
                struct FPResult TmpSP = g.getPath(vpOut, tpID2, eNodeID2, ID2); // ��eNodeID2��ʼ
                if (TmpSP.path.size() == 1) {
                    cout << "No path generated within for loop (in eTDKSPCompare)." << endl;
                    continue;
                }
                vPath = TmpSP.path;
                vPathEdge = TmpSP.pathEdge;
                vPathTime = TmpSP.vTime;

                //                mArcTmp = PathDeviationCost(vPath, vPathEdge, vPathTime, vpOut, mineID);
                //                benchmark::pHeap<3, int, int, int> ArcTmp(2*nodeNum);
                //                ArcTmp = Arc;
                g.PathDeviationCost(Arc, eID1Pos, pID, vPath, vPathEdge, vPathTime, vpOut, mineID);

                vector<pair<int, int> > mmPosTmp;
                while (!Arc.empty()) {
                    Arc.extract_min(mmArcEdgeID, mmArcReducedLength, mmArcPosition);
                    mmArcTmp.push_back(make_pair(mmArcEdgeID, mmArcReducedLength));
                    mmPosTmp.push_back(make_pair(mmArcEdgeID, mmArcPosition));
                }

                // d(p^(v_i, v_j)) = d(p) + c_ij where c_ij = d(v_j) + w(v_i, v_j) - d(v_i)
                //                int dist = vDistance[pID] + vSPTDistance[eNodeID2] + vEdge[mineID].length - vSPTDistance[eNodeID1] ;
                int devCost = g.DeviationCost(tpID1, mineID, vpOut);
                if (devCost < 0) {
                    cout << "devCost < 0 (in eTDKSPCompare)." << endl;
                    continue;
                }
                int dist = vDistance[pID] + devCost;
                vDistance.push_back(dist);

                vFather.push_back(pID);
                qPath.update(vDistance.size() - 1, dist);

                vPath.insert(vPath.begin(), eNodeID1);
                vPathEdge.insert(vPathEdge.begin(), mineID);
                vPathTime.insert(vPathTime.begin(), tpID1);

                vPath.insert(vPath.begin(), vvPathCandidate[pID].begin(), vvPathCandidate[pID].begin() + eID1Pos);
                vPathEdge.insert(vPathEdge.begin(), vvPathCandidateEdge[pID].begin(),
                                 vvPathCandidateEdge[pID].begin() + eID1Pos);
                vPathTime.insert(vPathTime.begin(), vvPathCandidateTime[pID].begin(),
                                 vvPathCandidateTime[pID].begin() + eID1Pos);
                // Make up the previous sub-path
                vvmArc.push_back(mmArcTmp);
                vvmPathNodePos.push_back(mmPosTmp);
                vvPathCandidate.push_back(vPath);
                vvPathCandidateEdge.push_back(vPathEdge);
                vvPathCandidateTime.push_back(vPathTime);
            }
        }
    }
    // cout << "k paths generated." << endl;

    if (gDebugQid >= 0) cout << "  [tDkSP] qid=" << gDebugQid << " k paths generated." << endl;
    return result;
}

// ===================== Block 4：单查询 =====================

void runOneQuery(Graph& g, OnlineQuery& q, int dT,
                 const std::string& spPrefix, const std::string& spSuf,
                 int& spid)
{
    q.v_cur = q.ID1;
    q.t_now = q.t;
    q.t_last = q.t;
    q.idxInTop1 = 0;
    q.finalPath.path     = {q.ID1};
    q.finalPath.pathEdge.clear();
    q.finalPath.vTime    = {q.t};

    auto tStart0 = std::chrono::high_resolution_clock::now();
    q.topk = tDkSP(g, q.v_cur, q.ID2, q.t_now, q.k, q.threshold);
    auto tEnd0 = std::chrono::high_resolution_clock::now();

    if (q.topk.empty()) { q.finished = true; return; }
    q.Vs = extractVsFromTopk(q.topk, q.v_cur, q.t_now);

    {
        LayerStat s0;
        s0.layerIdx = 0;
        s0.startNode = q.v_cur;
        s0.remainingEdges = (int)q.topk[0].pathEdge.size();
        s0.tdNodes = 0;
        s0.runningTime = std::chrono::duration<double>(tEnd0 - tStart0).count();
        q.layerStats.push_back(s0);
    }

    while (q.v_cur != q.ID2) {
        if (q.t_now >= q.t_last + dT) {
            auto tStart = std::chrono::high_resolution_clock::now();
            int startNode = q.v_cur;
            int remEdges  = q.topk.empty() ? 0 : (int)q.topk[0].pathEdge.size();

            // 1. 读新剖面
            std::string spfile = spPrefix + std::to_string(++spid) + spSuf;
            if (g.readSpeedProfile(spfile) != 0) {
                // 读不到新剖面：用当前 topk[0] 的 tail 走到 ID2
                const auto& p  = q.topk[0].path;
                const auto& pe = q.topk[0].pathEdge;
                const auto& vt = q.topk[0].vTime;
                int idx = -1;
                for (int i = 0; i < (int)p.size(); ++i)
                    if (p[i] == q.v_cur) { idx = i; break; }
                if (idx >= 0 && idx + 1 < (int)p.size()) {
                    FPResult seg;
                    seg.path.assign(p.begin() + idx, p.end());
                    seg.pathEdge.assign(pe.begin() + idx, pe.end());
                    seg.vTime.assign(vt.begin() + idx, vt.end());
                    q.finalPath.joint(seg);
                    q.v_cur = q.ID2;
                    q.t_now = vt.back();
                }
                q.finished = true;
                return;
            }

            // 2. 对每个分叉点 sp，用 topk 里经过该点的分支 tail 算 remainTime
            for (auto& sp : q.Vs) {
                sp.remainTime = INT_MAX;
                for (auto& fpr : q.topk) {
                    int pos = -1;
                    for (int k = 0; k < (int)fpr.path.size(); ++k)
                        if (fpr.path[k] == sp.nodeID) { pos = k; break; }
                    if (pos < 0) continue;

                    int curTime = sp.arrivalTime;
                    int total = 0;
                    for (int e = pos; e < (int)fpr.pathEdge.size(); ++e) {
                        int c = g.vEdge[fpr.pathEdge[e]].costFunction.getY(curTime);
                        total += c;
                        curTime += c;
                    }
                    if (total < sp.remainTime) sp.remainTime = total;
                }
                sp.totalCost = sp.prefixTime + sp.remainTime;
            }

            // 3. 选 totalCost 最小的分叉点
            auto best = std::min_element(q.Vs.begin(), q.Vs.end(),
                [](const SwitchPoint& a, const SwitchPoint& b){
                    return a.totalCost < b.totalCost;
                });
            if (best == q.Vs.end() || best->totalCost == INT_MAX) break;

            // 4. 拼接公共前缀 v_cur -> nodeID
            FPResult seg;
            seg.path     = best->pathNodes;
            seg.pathEdge = best->pathEdges;
            seg.vTime    = best->pathTimes;
            q.finalPath.joint(seg);

            // 5. 拼接分支 nodeID -> ID2（去掉分支首节点，因为已在前缀末尾）
            q.v_cur     = best->nodeID;
            q.t_now     = best->arrivalTime;
            q.t_last   += dT;
            q.idxInTop1 = 0;

            q.topk = tDkSP(g, q.v_cur, q.ID2, q.t_now, q.k, q.threshold);
            if (q.topk.empty()) break;
            q.Vs = extractVsFromTopk(q.topk, q.v_cur, q.t_now);

            auto tEnd = std::chrono::high_resolution_clock::now();
            {
                LayerStat stat;
                stat.layerIdx = (int)q.layerStats.size();
                stat.startNode = startNode;
                stat.remainingEdges = remEdges;
                stat.tdNodes = 0;
                stat.runningTime = std::chrono::duration<double>(tEnd - tStart).count();
                q.layerStats.push_back(stat);
            }

        } else {
            // 沿 top-1 推进一个节点
            const auto& p  = q.topk[0].path;
            const auto& pe = q.topk[0].pathEdge;
            const auto& vt = q.topk[0].vTime;
            int nxt = q.idxInTop1 + 1;
            if (nxt >= (int)p.size()) break;
            FPResult seg{{p[q.idxInTop1], p[nxt]}, {pe[q.idxInTop1]}, {vt[q.idxInTop1], vt[nxt]}};
            q.finalPath.joint(seg);
            q.idxInTop1 = nxt;
            q.v_cur     = p[nxt];
            q.t_now     = vt[nxt];
        }
    }

    // 补全到 ID2（理论上只有 break 才会走到这）
    if (!q.finalPath.path.empty() && q.finalPath.path.back() != q.ID2) {
        auto vpOut = g.BackwardTDFCat(q.ID2, q.v_cur);
        g.allEqual(vpOut);
        bool valid = false;
        for (auto& pr : vpOut)
            if (pr.first == q.v_cur && !pr.second.vX.empty()) { valid = true; break; }
        if (valid) {
            try {
                FPResult rem = g.getPath(vpOut, q.t_now, q.v_cur, q.ID2);
                if (rem.path.size() > 1) q.finalPath.joint(rem);
            } catch (...) {}
        }
    }

    if (q.finalPath.path.empty() || q.finalPath.path.back() != q.ID2) {
        cout << "[runOneQuery] Warning: finalPath does not reach ID2 for query "
             << q.ID1 << "->" << q.ID2 << ", size=" << q.finalPath.path.size() << endl;
    }

    // 记录层间 running time
    cout << "[layers] query " << q.ID1 << "->" << q.ID2
     << " totalLayers=" << q.layerStats.size() << endl;
    for (auto& s : q.layerStats) {
        cout << "  layer " << s.layerIdx
             << ": start=" << s.startNode
             << " remainingEdges=" << s.remainingEdges
             << " time=" << s.runningTime << "s" << endl;
    }

    q.finished = true;
}



// ===================== Block 5：单查询入口 =====================
void runOnlineSingle(Graph& g, vector<OnlineQuery>& queries, int dT,
                     const std::string& spPrefix, const std::string& spSuf,
                     int& spid) {
    for (auto& q : queries) {
        int localSpid = 0;

        cout << "[runOnlineSingle] query: ID1=" << q.ID1
             << " ID2=" << q.ID2 << " t=" << q.t
             << " k=" << q.k << " threshold=" << q.threshold << endl;

        runOneQuery(g, q, dT, spPrefix, spSuf, localSpid);

        cout << "[runOnlineSingle] result: path.size=" << q.finalPath.path.size()
             << " cost=" << (q.finalPath.path.empty() ? -1 : q.finalPath.getTravelTime())
             << " first=" << (q.finalPath.path.empty() ? -1 : q.finalPath.path.front())
             << " last=" << (q.finalPath.path.empty() ? -1 : q.finalPath.path.back())
             << " path=[";
        for (int i = 0; i < (int)q.finalPath.path.size(); ++i) {
            cout << q.finalPath.path[i];
            if (i != (int)q.finalPath.path.size() - 1) cout << ",";
        }
        cout << "]" << endl;
        cout << "-----------------------------------------------------------" << endl;
    }
}


// ===================== Block 6：多查询入口（占位） =====================
void runOnlineMulti(Graph& g, vector<OnlineQuery>& queries, int dT,
                    const std::string& spPrefix, const std::string& spSuf,
                    int& spid){
    int n = (int)queries.size();
    if (n == 0) return;

    // 1. 初始化每个 query
    for (int i = 0; i < n; ++i) {
        auto& q = queries[i];
        q.v_cur = q.ID1;
        q.t_now = q.t;
        q.t_last = q.t;
        q.idxInTop1 = 0;
        q.finalPath.path     = {q.ID1};
        q.finalPath.pathEdge.clear();
        q.finalPath.vTime    = {q.t};
        q.finished = false;
        q.topk = tDkSP(g, q.v_cur, q.ID2, q.t_now, q.k, q.threshold);
        if (q.topk.empty()) { q.finished = true; continue; }
        q.Vs = extractVsFromTopk(q.topk, q.v_cur, q.t_now);
    }

    // 2. 事件堆
    priority_queue<OnlineEvent> Eu, Ed;
    int nextQueryIdx = 0;   // queries 按 t 升序
    int currentTime  = queries[0].t;

    auto pushInitial = [&](int qid) {
        auto& q = queries[qid];
        if (q.finished) return;
        Ed.push({q.t_now, qid});
        Eu.push({q.t_last + dT, qid});
    };
    while (nextQueryIdx < n && queries[nextQueryIdx].t == currentTime)
        pushInitial(nextQueryIdx++);

    int globalProfileTime = currentTime;
    int spidLocal = 0;

    // 3. 主循环
    while (!Eu.empty() || !Ed.empty() || nextQueryIdx < n) {
        int nextT = INT_MAX;
        if (!Eu.empty()) nextT = min(nextT, Eu.top().t);
        if (!Ed.empty()) nextT = min(nextT, Ed.top().t);
        if (nextQueryIdx < n) nextT = min(nextT, queries[nextQueryIdx].t);

        // 新 query 到达
        while (nextQueryIdx < n && queries[nextQueryIdx].t == nextT) {
            pushInitial(nextQueryIdx);
            nextQueryIdx++;
        }

        // 取最早事件：Eu 优先（<=）
        bool isUpdate = false;
        OnlineEvent ev;
        if (!Eu.empty() && (Ed.empty() || Eu.top().t <= Ed.top().t)) {
            ev = Eu.top(); Eu.pop(); isUpdate = true;
        } else {
            ev = Ed.top(); Ed.pop(); isUpdate = false;
        }
        auto& q = queries[ev.qid];
        if (q.finished) continue;

        gDebugQid = ev.qid;
        cout << "[MULTI] qid=" << ev.qid
             << " ID1=" << q.ID1 << " ID2=" << q.ID2
             << " event=" << (isUpdate ? "Update" : "Deviation")
             << " t=" << ev.t
             << " v_cur=" << q.v_cur
             << " t_now=" << q.t_now
             << " t_last=" << q.t_last << endl;

        if (isUpdate) {
            // 推进全局剖面
            while (globalProfileTime < ev.t) {
                g.readSpeedProfile(spPrefix + std::to_string(++spidLocal) + spSuf);
                globalProfileTime += dT;
            }

            // 算 remainTime
            for (auto& sp : q.Vs) {
                sp.remainTime = INT_MAX;
                for (auto& fpr : q.topk) {
                    int pos = -1;
                    for (int k = 0; k < (int)fpr.path.size(); ++k)
                        if (fpr.path[k] == sp.nodeID) { pos = k; break; }
                    if (pos < 0) continue;
                    int curTime = sp.arrivalTime, total = 0;
                    for (int e = pos; e < (int)fpr.pathEdge.size(); ++e) {
                        int c = g.vEdge[fpr.pathEdge[e]].costFunction.getY(curTime);
                        total += c; curTime += c;
                    }
                    sp.remainTime = min(sp.remainTime, total);
                }
                sp.totalCost = sp.prefixTime + sp.remainTime;
            }
            auto best = std::min_element(q.Vs.begin(), q.Vs.end(),
                [](const SwitchPoint& a, const SwitchPoint& b){
                    return a.totalCost < b.totalCost; });
            if (best == q.Vs.end() || best->totalCost == INT_MAX) {
                q.finished = true; continue;
            }

            // 拼前缀，更新状态
            FPResult seg{best->pathNodes, best->pathEdges, best->pathTimes};
            q.finalPath.joint(seg);
            q.v_cur = best->nodeID;
            q.t_now = best->arrivalTime;
            q.t_last += dT;
            q.idxInTop1 = 0;

            // 重算 topk / Vs
            q.topk = tDkSP(g, q.v_cur, q.ID2, q.t_now, q.k, q.threshold);
            if (q.topk.empty()) { q.finished = true; continue; }
            q.Vs = extractVsFromTopk(q.topk, q.v_cur, q.t_now);

            if (q.v_cur == q.ID2) { q.finished = true; }
            else {
                Ed.push({q.t_now, ev.qid});
                Eu.push({q.t_last + dT, ev.qid});
            }
        } else {
            // Deviation：沿 top-1 推进一个节点
            const auto& p  = q.topk[0].path;
            const auto& pe = q.topk[0].pathEdge;
            const auto& vt = q.topk[0].vTime;
            int nxt = q.idxInTop1 + 1;
            if (nxt >= (int)p.size()) { q.finished = true; continue; }
            FPResult seg{{p[q.idxInTop1], p[nxt]}, {pe[q.idxInTop1]}, {vt[q.idxInTop1], vt[nxt]}};
            q.finalPath.joint(seg);
            q.idxInTop1 = nxt;
            q.v_cur = p[nxt];
            q.t_now = vt[nxt];

            if (q.v_cur == q.ID2) q.finished = true;
            else Ed.push({q.t_now, ev.qid});
        }
    }

    gDebugQid = -1;   // 关闭调试标记

    // 4. 输出
    for (auto& q : queries) {
        printf("Query %d->%d: size=%zu cost=%d\n",
               q.ID1, q.ID2, q.finalPath.path.size(),
               q.finalPath.path.empty() ? -1 : q.finalPath.getTravelTime());
    }

}