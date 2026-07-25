#pragma once

#include <algorithm>
#include <numeric>
#include <utility>
#include <vector>
#include <cassert>

namespace AlgorithmUtils
{
    namespace Detail
    {
        template<typename T>
        void ApplyPermutation(std::vector<T>& vec,
                              const std::vector<std::size_t>& indices)
        {
            std::vector<T> sorted;
            sorted.reserve(indices.size());

            for (std::size_t i : indices)
            {
                sorted.push_back(std::move(vec[i]));
            }

            vec = std::move(sorted);
        }
    }

    template<typename Key, typename... Ts>
    void Sort(std::vector<Key>& keys, std::vector<Ts>&... values)
    {
        const std::size_t size = keys.size();

        assert(((values.size() == size) && ...));

        std::vector<std::size_t> indices(size);
        std::iota(indices.begin(), indices.end(), 0);

        std::sort(indices.begin(), indices.end(),
            [&](std::size_t a, std::size_t b)
            {
                return keys[a] < keys[b];
            });

        Detail::ApplyPermutation(keys, indices);
        (Detail::ApplyPermutation(values, indices), ...);
    }
}