#pragma once

#include <vector>
#include <numeric>

namespace TiGER {
struct DSU {
    std::vector<int> p, siz;
    DSU(int n) { init(n); }
    void init(int n)
    {
        p.resize(n);
        std::iota(p.begin(), p.end(), 0);
        siz.assign(n, 1);
    }
    int leader(int x)
    {
        while (x != p[x]) {
            x = p[x] = p[p[x]];
        }
        return x;
    }
    bool same(int x, int y) { return leader(x) == leader(y); }
    bool merge(int x, int y)
    {
        x = leader(x), y = leader(y);
        if (x == y) {
            return false;
        }
        siz[x] += siz[y], p[y] = x;
        return true;
    }
    int size(int x) { return siz[leader(x)]; }
};
} // namespace  TiGER
