#pragma once

#include <cmath>
#include <queue>
#include <vector>

namespace TiGER {

template <typename T>
struct Fenwick {
    int n;
    std::vector<T> tr;

    Fenwick(int n_ = 0) { init(n_); }

    void init(int n_)
    {
        n = n_;
        tr.assign(n, T{});
    }
    void add(int x, const T &v)
    {
        for (int i = x + 1; i <= n; i += i & -i) {
            assert(i <= n);
            tr[i - 1] = tr[i - 1] + v;
        }
    }

    T sum(int x) const
    {
        T ans{};
        for (int i = x; i > 0; i -= i & -i) {
            ans = ans + tr[i - 1];
        }
        return ans;
    }

    T rangeSum(int l, int r) const { return sum(r) - sum(l); }

    int findFirst(const T &k) const
    {
        int ans = 0;
        T val{};
        for (int i = std::log2(n); i >= 0; --i) {
            int pos = ans | (1 << i);
            if (pos <= n && val + tr[pos - 1] < k) {
                ans = pos;
                val += tr[pos - 1];
            }
        }
        return ans;
    }

    int findLast(const T &k) const
    {
        int ans = 0;
        T val{};
        for (int i = std::log2(n); i >= 0; --i) {
            int pos = ans | (1 << i);
            if (pos <= n && val + tr[pos - 1] <= k) {
                ans = pos;
                val += tr[pos - 1];
            }
        }
        return ans - 1;
    }
};

// 先用multiset实现单点修改单点查询全局最小(修改的浮点数未知无法一次离散化)
template <typename T>
struct FenwickKth : public Fenwick<int> {
    using SuperClass = Fenwick<int>;
    std::vector<T> vals;
    std::priority_queue<T, std::vector<T>, std::greater<T>> pqVals;

    FenwickKth(int n_ = 0) {}
    FenwickKth(const std::vector<T> &values) { init(values); }

    void init(const std::vector<T> &values) { vals = values; }

    // 编号为pos的四面体质量
    T getVal(int pos) const { return vals[pos]; }

    // pos是四面体编号
    void update(int pos, const T &newVal) { vals[pos] = newVal; }

    // 全局第k小的四面体质量
    T kth(int k) const { return pqVals.top(); }
};

} // namespace TiGER
