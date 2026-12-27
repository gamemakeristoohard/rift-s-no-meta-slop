// Copyright 2026, lbgos
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief Controller LED detection on synthetic frames: merged, close, and false lights.
 */
#include "catch_amalgamated.hpp"
#include "internal/blobwatch.h"

#include <algorithm>
#include <cmath>
#include <random>
#include <vector>

namespace {

constexpr int width = 640;
constexpr int height = 480;
constexpr uint8_t pixel_threshold = 0x60;
constexpr uint8_t required_threshold = 0x80;

struct Frame
{
	std::vector<uint8_t> pixels = std::vector<uint8_t>(width * height, 20);

	//! Adds a filled ellipse or rectangle, with antialiased edges, keeping the brighter value.
	void
	draw(double cx, double cy, double a, double b, double degrees, double level, bool rectangle = false)
	{
		const double c = std::cos(degrees * M_PI / 180), s = std::sin(degrees * M_PI / 180);
		for (int y = 0; y < height; y++) {
			for (int x = 0; x < width; x++) {
				if (std::hypot(x - cx, y - cy) > std::hypot(a, b) + 2)
					continue;
				int inside = 0;
				for (int i = 0; i < 25; i++) {
					double dx = x + (i % 5 - 2) / 5.0 - cx, dy = y + (i / 5 - 2) / 5.0 - cy;
					double u = (dx * c + dy * s) / a, v = (dy * c - dx * s) / b;
					inside += rectangle ? std::max(std::fabs(u), std::fabs(v)) < 1 : u * u + v * v < 1;
				}
				uint8_t &p = pixels[y * width + x];
				p = std::max<uint8_t>(p, uint8_t(20 + (level - 20) * inside / 25));
			}
		}
	}
};

struct Watch
{
	blobwatch *bw = blobwatch_new(pixel_threshold, required_threshold);

	~Watch()
	{
		blobwatch_free(bw);
	}

	std::vector<blob>
	process(Frame &f)
	{
		xrt_frame frame = {};
		frame.width = width;
		frame.height = height;
		frame.stride = width;
		frame.format = XRT_FORMAT_L8;
		frame.data = f.pixels.data();
		blobservation *observation = nullptr;
		blobwatch_process(bw, &frame, &observation);
		REQUIRE(observation != nullptr);
		std::vector<blob> blobs(observation->blobs, observation->blobs + observation->num_blobs);
		blobwatch_release_observation(bw, observation);
		return blobs;
	}
};

std::vector<blob>
detect(Frame &f)
{
	return Watch().process(f);
}

const blob *
blob_near(const std::vector<blob> &blobs, double x, double y, double distance)
{
	for (const blob &b : blobs) {
		if (std::hypot(b.x - x, b.y - y) < distance)
			return &b;
	}
	return nullptr;
}

} // namespace

TEST_CASE("Two LEDs that touch are found as two, at any angle, size, and brightness")
{
	for (double diameter : {8.0, 16.0, 30.0, 44.0}) {
		for (int degrees = 0; degrees < 180; degrees += 15) {
			for (double second_level : {255.0, 170.0}) {
				CAPTURE(diameter, degrees, second_level);
				const double half = 0.45 * diameter;
				const double dx = half * std::cos(degrees * M_PI / 180);
				const double dy = half * std::sin(degrees * M_PI / 180);
				Frame f;
				f.draw(320.3 - dx, 240.6 - dy, diameter / 2, diameter / 2, 0, 255);
				f.draw(320.3 + dx, 240.6 + dy, diameter / 2, diameter / 2, 0, second_level);
				auto blobs = detect(f);
				REQUIRE(blobs.size() == 2);
				const double tolerance = std::max(0.6, 0.06 * diameter);
				CHECK(blob_near(blobs, 320.3 - dx, 240.6 - dy, tolerance) != nullptr);
				CHECK(blob_near(blobs, 320.3 + dx, 240.6 + dy, tolerance) != nullptr);
			}
		}
	}
}

TEST_CASE("A row of three touching LEDs is found as three")
{
	Frame f;
	for (int i = -1; i <= 1; i++)
		f.draw(300 + i * 11, 200 + i * 5, 6, 6, 0, 255);
	auto blobs = detect(f);
	REQUIRE(blobs.size() == 3);
	for (int i = -1; i <= 1; i++)
		CHECK(blob_near(blobs, 300 + i * 11, 200 + i * 5, 0.8) != nullptr);
}

TEST_CASE("One LED stays one blob, also seen from the side")
{
	for (double diameter : {5.0, 12.0, 30.0, 60.0, 90.0}) {
		for (double squash : {1.0, 0.6, 0.35}) {
			for (int degrees = 0; degrees < 180; degrees += 15) {
				CAPTURE(diameter, squash, degrees);
				Frame f;
				f.draw(320.3, 240.6, diameter / 2, std::max(1.0, diameter / 2 * squash), degrees, 255);
				auto blobs = detect(f);
				REQUIRE(blobs.size() == 1);
				CHECK(blobs[0].x == Catch::Approx(320.3).margin(0.3));
				CHECK(blobs[0].y == Catch::Approx(240.6).margin(0.3));
			}
		}
	}
}

TEST_CASE("Large lights that are not shaped like an LED are dropped")
{
	Frame pane, bar, whole_wall, too_large, frame_only;
	pane.draw(320, 240, 30, 24, 10, 255, true);
	bar.draw(320, 240, 60, 6, 30, 255, true);
	whole_wall.draw(320, 240, 300, 200, 0, 255, true);
	too_large.draw(320, 240, 60, 60, 0, 255);
	frame_only.draw(320, 240, 30, 30, 0, 255);
	for (int y = 220; y <= 260; y++)
		std::fill_n(&frame_only.pixels[y * width + 300], 41, 20);
	CHECK(detect(pane).empty());
	CHECK(detect(bar).empty());
	CHECK(detect(whole_wall).empty());
	CHECK(detect(too_large).empty());
	CHECK(detect(frame_only).empty());
}

TEST_CASE("A faint light beside an LED is cut off and does not pull its centre")
{
	Frame f;
	f.draw(300, 200, 8, 8, 0, 255);
	f.draw(315, 200, 8, 8, 0, 115);
	auto blobs = detect(f);
	REQUIRE(blobs.size() == 1);
	CHECK(blobs[0].x == Catch::Approx(300).margin(0.8));
	CHECK(blobs[0].y == Catch::Approx(200).margin(0.3));
}

TEST_CASE("Parts of a region that only meet further down are one blob")
{
	Frame f;
	for (int y = 100; y < 106; y++) {
		f.pixels[y * width + 50] = f.pixels[y * width + 54] = 255;
	}
	std::fill_n(&f.pixels[106 * width + 50], 5, 255);
	auto blobs = detect(f);
	REQUIRE(blobs.size() == 1);
	CHECK(blobs[0].area == 17);
	CHECK(blobs[0].left == 50);
	CHECK(blobs[0].width == 5);
	CHECK(blobs[0].top == 100);
	CHECK(blobs[0].height == 7);
}

TEST_CASE("Blob ids follow two LEDs that merge and part again")
{
	Watch watch;
	uint32_t left = 0, right = 0;
	for (int step = -12; step <= 12; step++) {
		CAPTURE(step);
		/* 0.8 diameters apart at the closest: the lights touch, and each is still found */
		const double half = 4.8 + std::abs(step) * 0.5;
		Frame f;
		f.draw(320 - half, 240, 6, 6, 0, 255);
		f.draw(320 + half, 240, 6, 6, 0, 255);
		auto blobs = watch.process(f);
		REQUIRE(blobs.size() == 2);
		const blob *l = blob_near(blobs, 320 - half, 240, 1);
		const blob *r = blob_near(blobs, 320 + half, 240, 1);
		REQUIRE(l != nullptr);
		REQUIRE(r != nullptr);
		if (step > -12) {
			CHECK(l->blob_id == left);
			CHECK(r->blob_id == right);
		}
		left = l->blob_id;
		right = r->blob_id;
	}
}

TEST_CASE("Noise frames stay within the blob limit")
{
	std::mt19937 random(1);
	Watch watch;
	for (int percent : {5, 30, 50, 70, 100}) {
		Frame f;
		for (uint8_t &p : f.pixels)
			p = int(random() % 100) < percent ? 255 : 0;
		CHECK(watch.process(f).size() <= MAX_BLOBS_PER_FRAME);
	}
}
