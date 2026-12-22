# Description

## Algorithm 1: Travel Time Constrained Top-k<sup>n</sup> Shortest Path Algorithm
### The algorithm is stored in TTCknSP.h.

1. Function *eTDKSPCompare* performs the k<sup>n</sup> paths preparation;

2. Function *selectResult* performs the continuous routing process；

3. Run main.cpp to watch the test result.

A test dataset is stored in the folder <ins>~/cmake-build-debug/data/~</ins>
1. portocoords.txt and portoroad.txt provide road network information;

2. portosp_gt.txt is a concatenated ground truth speed profile;

3. portosp0.txt is an initial speed profile obtained by a single time of prediction;

4. portosp1-7.txt are concatenated speed profile obtained by multiple times of prediction. 

### The running results show the following information:
1. The preparation process of top-k<sup>n</sup> paths within layers;

2. The final path concatenation for all queries under the region-based speed profile update;

3. The shortest path error compared to the result performed on the ground truth speed profile.

## Algorithm 2: Travel Time Constrained Top-kn Shortest Path Algorithm
### The algorithm is stored in onlineRouting.cpp.

1. Function *runOnlineSingle* performs the online routing for single query;

2. Function *runOnlineMulti* performs the online routing for multiple queries;

3. Function *tDKSP* is the Time-dependent Diversified Top-k Shortest Path Algorithm;

4. Run onlineMain.cpp to watch the test result.
