/* Copyright (C) 2011-2018 Bitcraze AB, 2025 Simon D. Levy * * This program
 * is free software: you can redistribute it and/or modify * it under the terms
 * of the GNU General Public License as published by * the Free Software
 * Foundation, in version 3.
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

#include <datatypes.hpp>
#include <firmware/fc/imu/lpf.hpp>

namespace hf {

    class Vec3Lpf {

        public:

            Vec3 output;

            Vec3Lpf() = default;

            Vec3Lpf(const Vec3 & output,
                    const LPF &x, const LPF &y, const LPF &z)
                : output(output), x_(x), y_(y), z_(z) {}

            Vec3Lpf& operator=(const Vec3Lpf& other) = default;

            static auto Apply(const Vec3Lpf & lpf, const Vec3 & in,
                    const float cutoff_freq) -> Vec3Lpf
            {
                const auto x = LPF::Apply(lpf.x_, in.x, cutoff_freq);
                const auto y = LPF::Apply(lpf.y_, in.y, cutoff_freq);
                const auto z = LPF::Apply(lpf.z_, in.z, cutoff_freq);

                const auto output = Vec3(x.output, y.output, z.output);

                return Vec3Lpf(output, x, y, z);
            }

        private:

            LPF x_;
            LPF y_;
            LPF z_;

    }; // class Vec3Lpf

} // namespace hf
