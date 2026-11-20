#include <doctest/doctest.h>

#include <Quanta/Simd/Wide.h>

#include <cmath>

using namespace Quanta;

namespace
{
	// Every operation of one register type, lane by lane against plain float maths.
	template <typename F>
	void CheckWidth()
	{
		using Ops = Simd::WideOps<F>;
		constexpr int N = Simd::kLanes<F>;

		alignas(64) float a[N], b[N], c[N], out[N];
		for (int i = 0; i < N; i++)
		{
			a[i] = 1.5f + i;
			b[i] = 0.5f * i - 1.0f;   // -1, -0.5, 0, 0.5, ...: negative, zero and positive lanes at every width
			c[i] = 3.0f - 0.5f * i;
		}

		const F fa = Ops::Load(a);
		const F fb = Ops::Load(b);
		const F fc = Ops::Load(c);

		SUBCASE("Arithmetic")
		{
			Simd::StoreUnaligned(fa + fb, out);
			for (int i = 0; i < N; i++) CHECK(out[i] == a[i] + b[i]);

			Simd::StoreUnaligned(fa - fb, out);
			for (int i = 0; i < N; i++) CHECK(out[i] == a[i] - b[i]);

			Simd::StoreUnaligned(fa * fb, out);
			for (int i = 0; i < N; i++) CHECK(out[i] == a[i] * b[i]);

			Simd::StoreUnaligned(fb / fa, out);
			for (int i = 0; i < N; i++) CHECK(out[i] == doctest::Approx(b[i] / a[i]));

			Simd::StoreUnaligned(-fb, out);
			for (int i = 0; i < N; i++) CHECK(out[i] == -b[i]);

			Simd::StoreUnaligned(Simd::Abs(fb), out);
			for (int i = 0; i < N; i++) CHECK(out[i] == std::abs(b[i]));

			Simd::StoreUnaligned(Simd::Min(fb, fc), out);
			for (int i = 0; i < N; i++) CHECK(out[i] == std::fmin(b[i], c[i]));

			Simd::StoreUnaligned(Simd::Max(fb, fc), out);
			for (int i = 0; i < N; i++) CHECK(out[i] == std::fmax(b[i], c[i]));

			Simd::StoreUnaligned(Simd::Sqrt(fa), out);
			for (int i = 0; i < N; i++) CHECK(out[i] == doctest::Approx(std::sqrt(a[i])));

			// One rounding with FMA, two without: equal up to the last bit.
			Simd::StoreUnaligned(Simd::MulAdd(fa, fb, fc), out);
			for (int i = 0; i < N; i++) CHECK(out[i] == doctest::Approx(a[i] * b[i] + c[i]));

			Simd::StoreUnaligned(Simd::NegMulAdd(fa, fb, fc), out);
			for (int i = 0; i < N; i++) CHECK(out[i] == doctest::Approx(c[i] - a[i] * b[i]));
		}

		SUBCASE("Masks and select")
		{
			// Lanes where b > 0 take a, the others take c.
			const auto positive = Simd::Greater(fb, Ops::Zero());
			Simd::StoreUnaligned(Simd::Select(positive, fa, fc), out);

			int expectedBits = 0;
			for (int i = 0; i < N; i++)
			{
				CAPTURE(i);
				CHECK(out[i] == (b[i] > 0.0f ? a[i] : c[i]));
				if (b[i] > 0.0f)
					expectedBits |= 1 << i;
			}
			CHECK(Simd::MoveMask(positive) == expectedBits);
			CHECK(Simd::Any(positive));
			CHECK_FALSE(Simd::All(positive));

			// b <= 0 is exactly the other lanes.
			const auto notPositive = Simd::LessEqual(fb, Ops::Zero());
			CHECK(Simd::MoveMask(Simd::Not(positive)) == Simd::MoveMask(notPositive));
			CHECK(Simd::MoveMask(Simd::And(positive, notPositive)) == 0);
			CHECK(Simd::All(Simd::Or(positive, notPositive)));
			CHECK(Simd::MoveMask(Simd::AndNot(positive, notPositive)) == expectedBits);
		}

		SUBCASE("Columns: rows in, transposed, rows back out")
		{
			alignas(16) float rows[N][4];
			alignas(16) float written[N][4];
			const float* in[N];
			float* back[N];

			for (int i = 0; i < N; i++)
			{
				for (int k = 0; k < 4; k++)
				{
					rows[i][k] = 10.0f * i + k;   // row i, component k
					written[i][k] = -1.0f;
				}
				in[i] = rows[i];
				back[i] = written[i];
			}

			F x, y, z, w;
			Simd::LoadColumns(in, x, y, z, w);

			// Column k holds component k of every row, lane i = row i.
			const F columns[4] = { x, y, z, w };
			for (int k = 0; k < 4; k++)
			{
				Simd::StoreUnaligned(columns[k], out);
				for (int i = 0; i < N; i++)
				{
					CAPTURE(k);
					CAPTURE(i);
					CHECK(out[i] == rows[i][k]);
				}
			}

			// Back to rows, writing all but the last one.
			Simd::StoreColumns(x, y, z, w, back, N - 1);
			for (int i = 0; i < N - 1; i++)
				for (int k = 0; k < 4; k++)
					CHECK(written[i][k] == rows[i][k]);

			for (int k = 0; k < 4; k++)
				CHECK(written[N - 1][k] == -1.0f);   // past 'count': untouched
		}
	}
}

TEST_SUITE("SIMD")
{
	TEST_CASE("Float4 matches plain float maths")
	{
		CheckWidth<Simd::Float4>();
	}

#if defined(__AVX2__)
	TEST_CASE("Float8 matches plain float maths")
	{
		CheckWidth<Simd::Float8>();
	}
#endif

#if defined(__AVX512F__)
	TEST_CASE("Float16 matches plain float maths")
	{
		CheckWidth<Simd::Float16>();
	}
#endif

	TEST_CASE("FloatW is the build's widest type")
	{
		CHECK(Simd::kLanes<Simd::FloatW> == Simd::kWidth);
	}
}