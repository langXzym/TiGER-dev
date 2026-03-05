#include <Eigen/Core>

#include <algorithm>
#include <map>
#include <set>
#include <stack>
#include <unordered_map>
#include <vector>

using vec2d = Eigen::Vector2d;
using vec2i = Eigen::Vector2i;

bool GetAllLoop_noRecursion(int num, std::vector<vec2i>& topo, std::vector<std::vector<int>>& loops)
{
    std::vector<std::vector<int>> G(num);
    std::map<std::array<int, 2>, int> mp;
    std::vector<bool> vis(num, 0);
    std::vector<int> path;
    std::unordered_map<int, std::set<int>> point_neighbor;
    std::unordered_map<int, int> point_degree;

    for( int i = 0; i < topo.size(); i++ )
    {
        G[topo[i].x()].push_back(topo[i].y());
        G[topo[i].y()].push_back(topo[i].x());

        point_neighbor[topo[i].x()].insert(topo[i].y());
        point_neighbor[topo[i].y()].insert(topo[i].x());
    }

    for( const auto& neighbor : point_neighbor )
    {
        point_degree[neighbor.first] = neighbor.second.size();
    }
    //dfs_loop_iterative(0, point_degree, G, loops);
    //for( int i = 0; i < num; i++ )
    //{
    //    if( vis[i] )
    //        continue;
    //    // std::cout << "vis is " << i << "\n";
    //    path.push_back(i);
    //    dfs_loop(i, -1, vis, point_degree, G, path, loops);
    //    //dfs_loop_noRecursion(i, -1, vis, point_degree, G, path, loops);
    //    path.pop_back();
    //}
    for (int i = 0; i < num; i++) {
        if (!G[i].empty() && point_degree[i] > 0) {
            dfs_loop_iterative(i, -1, vis, point_degree, G, path, loops);
        }
    }
    return 1;
}

void dfs_loop_iterative(int start, int pre,
    std::vector<bool>& vis,
    std::unordered_map<int, int>& point_degree,
    std::vector<std::vector<int>>& G,
    std::vector<int>& path,
    std::vector<std::vector<int>>& loop_lst) {

    std::stack<int> node_stack;   //   ǰ ڵ 
    std::stack<int> pre_stack;    //    ڵ 
    std::stack<int> idx_stack;    //        ڼ    ھ 

    std::set<std::vector<int>> unique_loops; //  洢ȥ غ Ļ 

    node_stack.push(start);
    pre_stack.push(-1);
    idx_stack.push(0);
    path.push_back(start);
    vis[start] = true;

    while (!node_stack.empty()) {
        int cur = node_stack.top();
        int pre = pre_stack.top();
        int idx = idx_stack.top();

        if (idx >= (int)G[cur].size()) {
            //     
            vis[cur] = false;
            node_stack.pop();
            pre_stack.pop();
            idx_stack.pop();
            path.pop_back();
            continue;
        }

        //      idx
        idx_stack.top()++;

        int next = G[cur][idx];
        if (next == pre || point_degree[next] == 0) continue;

        //         ѷ  ʵĵ      ҵ   
        if (vis[next]) {
            std::vector<int> tmp;
            for (int i = path.size() - 1; i >= 0; i--) {
                tmp.push_back(path[i]);
                if (path[i] == next) break;
            }

            if (tmp.size() > 1) {
                //      & ȥ  
                std::vector<int> sorted_tmp = tmp;
                std::sort(sorted_tmp.begin(), sorted_tmp.end());

                if (unique_loops.find(sorted_tmp) == unique_loops.end()) {
                    unique_loops.insert(sorted_tmp);
                    loop_lst.push_back(tmp);
                    for (int v : tmp) point_degree[v] -= 2;
                }
            }
            continue;
        }

        //   һ η    next
        vis[next] = true;
        path.push_back(next);
        node_stack.push(next);
        pre_stack.push(cur);
        idx_stack.push(0);
    }
}