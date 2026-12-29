#pragma once

// Points and directions on the ground. Headings are clockwise from +Y, as everywhere else.

#include "Math/LocomotionMath.h"

#include <cmath>

namespace OSF::Locomotion::Math
{
	struct Vec2
	{
		float x = 0.0f, y = 0.0f;

		friend Vec2 operator+(Vec2 a, Vec2 b) noexcept { return { a.x + b.x, a.y + b.y }; }
		friend Vec2 operator-(Vec2 a, Vec2 b) noexcept { return { a.x - b.x, a.y - b.y }; }
		friend Vec2 operator*(Vec2 a, float by) noexcept { return { a.x * by, a.y * by }; }
		[[nodiscard]] float Length() const noexcept { return FastHypot(x, y); }
		[[nodiscard]] float Heading() const noexcept { return std::atan2(x, y); }
		[[nodiscard]] Vec2  Limited(float most) const noexcept
		{
			const float length = Length();
			return length > most ? *this * (most / length) : *this;
		}
	};

	[[nodiscard]] inline float Dot(Vec2 a, Vec2 b) noexcept { return a.x * b.x + a.y * b.y; }
	[[nodiscard]] inline Vec2  Ahead(float heading) noexcept { return { std::sin(heading), std::cos(heading) }; }
	[[nodiscard]] inline Vec2  RightOf(float heading) noexcept { return { std::cos(heading), -std::sin(heading) }; }
	[[nodiscard]] inline Vec2  Turned(Vec2 v, float clockwise) noexcept
	{
		const float c = std::cos(clockwise), s = std::sin(clockwise);
		return { v.x * c + v.y * s, v.y * c - v.x * s };
	}
	[[nodiscard]] inline float Between(Vec2 a, Vec2 b) noexcept { return std::abs(WrapPi(a.Heading() - b.Heading())); }
}
