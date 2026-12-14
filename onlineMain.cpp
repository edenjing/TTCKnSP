#include "graph.h"
#include "TTCknSP.h"
#include "onlineRouting.h"

static void runMultiQueryRouting(Graph& g) {
    cout << "----------------------" << endl;
    cout << "Online Routing for Multi Queries" << endl;

    // 重新构造一份 OnlineQuery，避免单查询跑完后 q 状态被污染
    vector<OnlineQuery> onlineQs;
    onlineQs.reserve(g.Queries.size());
    for (auto& q : g.Queries) {
        OnlineQuery oq;
        oq.ID1 = q.ID1; oq.ID2 = q.ID2; oq.t = q.t;
        oq.k = g.k; oq.threshold = g.threshold;
        onlineQs.push_back(oq);
    }
    // 按出发时间排序（runOnlineMulti 假设按 t 升序）
    std::sort(onlineQs.begin(), onlineQs.end(),
        [](const OnlineQuery& a, const OnlineQuery& b){ return a.t < b.t; });

    int spid = 0;
    auto t1 = std::chrono::high_resolution_clock::now();
    runOnlineMulti(g, onlineQs, g.dT, g.spfile_pre, g.spfile_suf, spid);
    auto t2 = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double> ts = t2 - t1;

    for (auto& oq : onlineQs) {
        if (!oq.finalPath.path.empty())
            printf("Query %d->%d: cost %d, nodes %zu\n",
                   oq.ID1, oq.ID2,
                   oq.finalPath.getTravelTime(),
                   oq.finalPath.path.size());
    }
    cout << "Average multi-query online time: "
         << ts.count() / onlineQs.size() << "s" << endl;
}

int main()
{
    std::string dir = "data/";
    string roadfile   = dir + "portoroad.txt";
    string spfile     = dir + "portosp0.txt";
    string spfile_pre = dir + "portosp";
    string spfile_suf = ".txt";
    string queryfilename = dir + "portoquery.txt";
    string mapfile    = dir + "portocoords.txt";

    pmGraph g = pmGraph();
    g.readRoad(roadfile);
    g.readMap(mapfile);
    g.readSpeedProfile(spfile);
    g.readQuery(queryfilename);
    g.initCoherence();
    g.createCoherence();

    g.k = 5;
    // g.dT = 2000;
    g.dT = 500;
    g.uT = 20;
    g.threshold = 0.9;
    g.spfile_pre = spfile_pre;
    g.spfile_suf = spfile_suf;

    int spid = 0;
    vector<OnlineQuery> onlineQs;
    for (auto& q : g.Queries) {
        OnlineQuery oq;
        oq.ID1 = q.ID1; oq.ID2 = q.ID2; oq.t = q.t;
        oq.k = g.k; oq.threshold = g.threshold;
        onlineQs.push_back(oq);

        if ((int)onlineQs.size() >= 20) break; //取少量测试
    }

    cout << "Online Queries Loaded." << endl;


    // cout << "----------------------" << endl;
    // cout << "Online Routing for Single Query" << endl;
    auto t1 = std::chrono::high_resolution_clock::now();
    runOnlineSingle(g, onlineQs, g.dT, g.spfile_pre, g.spfile_suf, spid);

    auto t2 = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double> ts = t2 - t1;

    // 单查询结果分析
    for (auto& oq : onlineQs) {
        if (!oq.finalPath.path.empty())
            printf("Query %d->%d: cost %d, nodes %zu\n",
                   oq.ID1, oq.ID2,
                   oq.finalPath.getTravelTime(),
                   oq.finalPath.path.size());
    }

    cout << "Average single-query online time: "
         << ts.count() / onlineQs.size() << "s" << endl;
    return 0;

    // 多查询
    // runMultiQueryRouting(g);

    return 0;
}

