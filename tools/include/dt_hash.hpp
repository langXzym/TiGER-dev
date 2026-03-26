#pragma once

#include <algorithm>
#include <cassert>
#include <cmath>
#include <functional>
#include <map>
#include <math.h>
#include <utility>
#include <vector>

namespace TiGER {
/**
 * @class TriHasher
 * @brief 基于三角形顶点索引的哈希容器模板类
 * @tparam T 存储值的类型
 * @note
 * 功能说明：
 * 1. 提供基于三个顶点索引(n1,n2,n3)的快速查找、插入和删除功能
 * 2. 自动维护顶点索引的有序性(通过sort方法)
 * 3. 支持迭代器遍历所有存储的元素
 * 4. 使用两级存储结构提高查找效率
 *
 * 实现特点：
 * - 使用vector+vector的二级结构存储数据
 * - 第一级索引为排序后的n1
 * - 第二级存储包含n2,n3和值的结构体
 * - 通过union实现索引的快速比较
 * - 提供完整的迭代器支持
 */
template <class T> class TriHasher {
public:
    TriHasher();
    void add(int n1, int n2, int n3, const T &val);
    T get(int n1, int n2, int n3);
    T *find(int n1, int n2, int n3);
    bool erase(int n1, int n2, int n3);
    void clear()
    {
        tris.clear();
    }
    void clearNode(int n1)
    {
        tris[n1].clear();
    }

    typedef union {
        long long hash;
        struct MyStruct {
            int n3;
            int n2;
        } idx;
    } TriIndexUnion;

    struct TriInfo {
        TriIndexUnion idxunion;
        T val;
    };

    class Iterator {
    public:
        T &operator*()
        {
            return it->val;
        }

        T *operator->()
        {
            return &(it->val);
        }

        bool operator==(const Iterator &rhs)
        {
            return n1 == rhs.n1 && it == rhs.it;
        }

        bool operator!=(const Iterator &rhs)
        {
            return n1 != rhs.n1 || it != rhs.it;
        }

        int n1, n2, n3;

    private:
        Iterator(int n1, int n2, int n3, const typename std::vector<TriInfo>::iterator &ait)
            : n1(n1)
            , n2(n2)
            , n3(n3)
            , it(ait)
        {}

        friend TriHasher;
        typename std::vector<TriInfo>::iterator it;
    };

    Iterator begin();
    Iterator end();
    Iterator next(const Iterator &it);

private:
    std::vector<std::vector<TriInfo>> tris;

    void sort(int &n0, int &n1, int &n2)
    {
        int idx = (n0 + n1 + n2) % 3;
        switch (idx) {
            case 0:
                // ��С��������
                if (n0 > n1) {
                    std::swap(n0, n1);
                }
                if (n1 > n2) {
                    std::swap(n1, n2);
                }
                if (n0 > n1) {
                    std::swap(n0, n1);
                }
                break;
            case 1:
                // ��С��ĩλ���ڶ�������λ
                if (n0 < n2) {
                    std::swap(n0, n2);
                }
                if (n1 < n2) {
                    std::swap(n1, n2);
                }
                if (n0 > n1) {
                    std::swap(n0, n1);
                }
                break;
            case 2:
                // ��С�ڵڶ�λ���ڶ�����ĩλ
                if (n0 < n1) {
                    std::swap(n0, n1);
                }
                if (n2 < n1) {
                    std::swap(n1, n2);
                }
                if (n2 > n0) {
                    std::swap(n0, n2);
                }
                break;
        }
    }
};

template <class T> TriHasher<T>::TriHasher()
{
    tris.emplace_back();
}

template <class T> T TriHasher<T>::get(int n1, int n2, int n3)
{
    sort(n1, n2, n3);
    const auto &tris_n1 = tris[n1];
    for (const auto &tri : tris_n1) {
        if (tri.idxunion.idx.n2 == n2 && tri.idxunion.idx.n3 == n3) {
            return tri.val;
        }
    }
    return -1;
}

template <class T> T *TriHasher<T>::find(int n1, int n2, int n3)
{
    sort(n1, n2, n3);
    if (n1 >= tris.size()) {
        return nullptr;
    }
    auto &tris_n1 = tris[n1];
    TriIndexUnion idxunion;
    idxunion.idx.n2 = n2;
    idxunion.idx.n3 = n3;
    for (auto &tri : tris_n1) {
        if (tri.idxunion.hash == idxunion.hash) {
            return &tri.val;
        }
    }
    return nullptr;
}

template <class T> void TriHasher<T>::add(int n1, int n2, int n3, const T &val)
{
    sort(n1, n2, n3);
    T *pval = find(n1, n2, n3);
    if (pval) {
        *pval = val;
        return;
    }
    if (n1 >= tris.size()) {
        tris.resize(n1 + 1);
    }
    tris[n1].emplace_back();
    tris[n1].back().idxunion.idx.n2 = n2;
    tris[n1].back().idxunion.idx.n3 = n3;
    tris[n1].back().val = val;
}

template <class T> bool TriHasher<T>::erase(int n1, int n2, int n3)
{
    sort(n1, n2, n3);
    if (n1 >= tris.size()) {
        return false;
    }
    auto &tris_n1 = tris[n1];
    TriIndexUnion idxunion;
    idxunion.idx.n2 = n2;
    idxunion.idx.n3 = n3;
    for (auto it = tris_n1.begin(); it != tris_n1.end(); it++) {
        if (it->idxunion.hash == idxunion.hash) {
            tris_n1.erase(it);
            return true;
        }
    }
    return false;
}

template <class T> inline typename TriHasher<T>::Iterator TriHasher<T>::begin()
{
    int n = 0;
    for (; n < tris.size() && tris[n].empty(); n++);
    if (n == tris.size()) {
        return end();
    }
    return Iterator(n, tris[n][0].idxunion.idx.n2, tris[n][0].idxunion.idx.n3, tris[n].begin());
}

template <class T> inline typename TriHasher<T>::Iterator TriHasher<T>::end()
{
    return Iterator(tris.size() - 1, -1, -1, tris.back().end());
}

template <class T> inline typename TriHasher<T>::Iterator TriHasher<T>::next(const Iterator &it)
{
    int n = it.n1;
    typename std::vector<TriInfo>::iterator vit = it.it;
    if (n == tris.size() - 1 && vit == tris.back().end()) {
        return it;
    }
    vit++;
    while (true) {
        if (n == tris.size() - 1 && vit == tris.back().end()) {
            return end();
        }
        if (vit == tris[n].end()) {
            n++;
            vit = tris[n].begin();
        } else {
            break;
        }
    }
    return Iterator(n, vit->idxunion.idx.n2, vit->idxunion.idx.n3, vit);
}

/**
 * @class EdgeHasher
 * @brief 基于边索引的哈希容器模板类
 * @tparam T 存储值的类型
 * @note
 * 功能说明：
 * 1. 提供基于两个顶点索引(n1,n2)的快速查找、插入和删除功能
 * 2. 自动维护顶点索引的有序性(n1 <= n2)
 * 3. 支持迭代器遍历所有存储的元素
 * 4. 使用两级存储结构提高查找效率
 *
 * 实现特点：
 * - 使用vector+vector的二级结构存储数据
 * - 第一级索引为排序后的n1
 * - 第二级存储包含n2和值的结构体
 * - 提供完整的迭代器支持
 * - 自动处理索引排序和边界情况
 */
template <class T> class EdgeHasher {
public:
    EdgeHasher();
    void add(int n1, int n2, const T &val);
    T get(int n1, int n2);
    T *find(int n1, int n2);
    bool erase(int n1, int n2);
    void clear()
    {
        egs.clear();
        egs.emplace_back();
    }
    void clearNode(int n1)
    {
        egs[n1].clear();
    }

    struct EdgeInfo {
        int n2;
        T val;
    };

    class Iterator {
    public:
        T &operator*()
        {
            return it->val;
        }

        T *operator->()
        {
            return &(it->val);
        }

        bool operator==(const Iterator &rhs)
        {
            return n1 == rhs.n1 && it == rhs.it;
        }

        bool operator!=(const Iterator &rhs)
        {
            return n1 != rhs.n1 || it != rhs.it;
        }

        int n1, n2;

    private:
        Iterator(int n1, int n2, const typename std::vector<EdgeInfo>::iterator &ait)
            : n1(n1)
            , n2(n2)
            , it(ait)
        {}

        friend EdgeHasher;
        typename std::vector<EdgeInfo>::iterator it;
    };

    Iterator begin();
    Iterator end();
    Iterator next(const Iterator &it);

private:
    std::vector<std::vector<EdgeInfo>> egs;

    void sort(int &n1, int &n2)
    {
        if (n1 > n2) {
            std::swap(n1, n2);
        }
    }
};

template <class T> typename EdgeHasher<T>::Iterator EdgeHasher<T>::begin()
{
    int n = 0;
    for (; n < egs.size() && egs[n].empty(); n++);
    if (n == egs.size()) {
        return end();
    }
    return Iterator(n, egs[n][0].n2, egs[n].begin());
}

template <class T> typename EdgeHasher<T>::Iterator EdgeHasher<T>::end()
{
    return Iterator(egs.size() - 1, -1, egs.back().end());
}

template <class T> inline typename EdgeHasher<T>::Iterator EdgeHasher<T>::next(const EdgeHasher<T>::Iterator &it)
{
    int n = it.n1;
    typename std::vector<EdgeInfo>::iterator vit = it.it;
    if (n == egs.size() - 1 && vit == egs.back().end()) {
        return it;
    }
    vit++;
    while (true) {
        if (n == egs.size() - 1 && vit == egs.back().end()) {
            return end();
        }
        if (vit == egs[n].end()) {
            n++;
            vit = egs[n].begin();
        } else {
            break;
        }
    }
    return Iterator(n, vit->n2, vit);
}

template <class T> bool EdgeHasher<T>::erase(int n1, int n2)
{
    sort(n1, n2);
    if (n1 >= egs.size()) {
        return false;
    }
    auto &egs_n1 = egs[n1];
    for (auto it = egs_n1.begin(); it != egs_n1.end(); it++) {
        if (it->n2 == n2) {
            egs_n1.erase(it);
            return true;
        }
    }
    return false;
}

template <class T> void EdgeHasher<T>::add(int n1, int n2, const T &val)
{
    sort(n1, n2);
    T *pval = find(n1, n2);
    if (pval) {
        *pval = val;
        return;
    }
    if (n1 >= egs.size()) {
        egs.resize(n1 + 1);
    }
    egs[n1].emplace_back();
    egs[n1].back().n2 = n2;
    egs[n1].back().val = val;
}

template <class T> EdgeHasher<T>::EdgeHasher()
{
    egs.emplace_back();
}

template <class T> T EdgeHasher<T>::get(int n1, int n2)
{
    sort(n1, n2);
    const auto &egs_n1 = egs[n1];
    for (const auto &eg : egs_n1) {
        if (eg.n2 == n2) {
            return eg.val;
        }
    }
    return -1;
}

template <class T> T *EdgeHasher<T>::find(int n1, int n2)
{
    sort(n1, n2);
    if (n1 >= egs.size()) {
        return nullptr;
    }
    auto &egs_n1 = egs[n1];
    if (egs_n1.empty()) {
        return nullptr;
    }
    for (auto &eg : egs_n1) {
        if (eg.n2 == n2) {
            return &eg.val;
        }
    }
    return nullptr;
}

} // namespace TiGER
