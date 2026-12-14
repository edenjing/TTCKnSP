#ifndef TTCK_FINAL_ONLINEROUTING_H
#define TTCK_FINAL_ONLINEROUTING_H

#include "graph.h"

// ===== 共用结构：单查询和多查询都用 =====
struct SwitchPoint {
    int nodeID = -1;
    int arrivalTime = 0;
    int prefixTime = 0;
    int remainTime = INT_MAX;
    int totalCost = INT_MAX;
    vector<int> pathNodes;
    vector<int> pathEdges;
    vector<int> pathTimes;
};

// ===== 层状态 =====
struct LayerStat {
    int layerIdx = -1;
    int startNode = -1;
    int remainingEdges = 0;
    int tdNodes = 0;
    double runningTime = 0.0;
};

// ===== 查询状态：单查询和多查询共用 =====
struct OnlineQuery {
    int ID1 = -1, ID2 = -1, t = 0;
    int k = 5;
    double threshold = 0.9;

    int v_cur = -1;
    int t_now = 0;
    int t_last = 0;
    int idxInTop1 = 0;

    vector<FPResult> topk;
    vector<SwitchPoint> Vs;
    FPResult finalPath;
    bool finished = false;

    vector<LayerStat> layerStats;   // ← 加这一行
};

// ===== 多查询事件（后面实现 runOnlineMulti 用） =====
struct OnlineEvent {
    int t = 0;
    int qid = -1;
    bool isUpdate = false;
    bool operator<(const OnlineEvent& o) const { return t > o.t; }  // 小顶堆
};

// ===== 共用工具函数 =====
vector<SwitchPoint> extractVsFromTop1(const FPResult& top1, int v_cur,
                                      int t_now, int dT);
int sumLatestEdgeCost(Graph& g, const vector<int>& pathEdge,
                      int startIdx, int arrivalTime);
vector<FPResult> tDkSP(Graph& g, int ID1, int ID2, int t, int k, double threshold);

// ===== 单查询内部：跑一个 query =====
void runOneQuery(Graph& g, OnlineQuery& q, int dT,
                 const std::string& spPrefix, const std::string& spSuf,
                 int& spid);

// ===== 单查询入口：遍历所有 query，每个独立跑 =====
void runOnlineSingle(Graph& g, vector<OnlineQuery>& queries, int dT,
                     const std::string& spPrefix, const std::string& spSuf,
                     int& spid);

// ===== 多查询入口：事件驱动，先占位 =====
void runOnlineMulti(Graph& g, vector<OnlineQuery>& queries, int dT,
                    const std::string& spPrefix, const std::string& spSuf,
                    int& spid);


#endif //TTCK_FINAL_ONLINEROUTING_H
