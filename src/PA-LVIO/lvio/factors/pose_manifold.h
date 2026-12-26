/*
 * Copyright (C) 2026 i2Nav Group, Wuhan University
 *
 *     Author : Hailiang Tang
 *    Contact : thl@whu.edu.cn
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

#ifndef POSE_MANIFOLD_H
#define POSE_MANIFOLD_H

#include <ceres/ceres.h>

#if CERES_VERSION_MAJOR == 2 && CERES_VERSION_MINOR < 1
class PoseManifold : public ceres::LocalParameterization {
#else
class PoseManifold : public ceres::Manifold {
#endif

public:
#if CERES_VERSION_MAJOR == 2 && CERES_VERSION_MINOR < 1
    bool Plus(const double *x, const double *delta, double *out) const override;
    int GlobalSize() const override { return AmbientSize(); }
    int LocalSize() const override { return TangentSize(); }
    bool ComputeJacobian(const double *x, double *j) const override { return PlusJacobian(x, j); }
    int AmbientSize() const;
    int TangentSize() const;
    bool PlusJacobian(const double *x, double *j) const;
    bool Minus(const double *y, const double *x, double *out) const;
    bool MinusJacobian(const double *x, double *j) const;
#else
    int AmbientSize() const override;
    int TangentSize() const override;

    bool Plus(const double *x, const double *delta, double *x_plus_delta) const override;
    bool PlusJacobian(const double *x, double *jacobian) const override;

    bool Minus(const double *y, const double *x, double *y_minus_x) const override;
    bool MinusJacobian(const double *x, double *jacobian) const override;
#endif
};

#endif // POSE_MANIFOLD_H