/**
 * Copyright (C) 2011-2022 Bitcraze AB, 2025 Simon D. Levy
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, in version 3.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program. If not, see <http://www.gnu.org/licenses/>.
 */

#pragma once

namespace hf {

    class Vec3SubSampler {

        public:

            float conversion_factor;
            Vec3 sum;
            Vec3 sub_sample;
            uint32_t count;

            Vec3SubSampler() = default;

            Vec3SubSampler& operator=(const Vec3SubSampler& other) = default;
 
            Vec3SubSampler
                (const float conversion_factor,
                 const Vec3 sum={},
                 const Vec3 sub_sample={},
                 const uint32_t count={})
                :
                    conversion_factor(conversion_factor),
                    sum(sum),
                    sub_sample(sub_sample),
                    count(count) {}

            static auto Accumulate(const Vec3SubSampler & sub_sampler,
                    const Vec3 & sample) -> Vec3SubSampler
            {
                const auto sum = sub_sampler.sum;

                return Vec3SubSampler(
                        sub_sampler.conversion_factor,
                        Vec3(
                            sum.x + sample.x,
                            sum.y + sample.y,
                            sum.z + sample.z),
                        sub_sampler.sub_sample,
                        sub_sampler.count + 1);
            }

            static auto Finalize(const Vec3SubSampler & sub_sampler
                    )-> Vec3SubSampler
            {
                const auto count = sub_sampler.count;
                const auto sum = sub_sampler.sum;
                const auto conversion_factor = sub_sampler.conversion_factor;

                return sub_sampler.count > 0 ?

                    Vec3SubSampler(
                            conversion_factor,
                            Vec3(), // sum
                            Vec3(
                                sum.x * conversion_factor / count,
                                sum.y * conversion_factor / count,
                                sum.z * conversion_factor / count),
                            0) :        // count

                        sub_sampler;
            }

    };
}
