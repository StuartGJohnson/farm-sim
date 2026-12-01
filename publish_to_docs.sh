#!/bin/bash

cp -r ./debug_out/missions/short_route_4_r2p3_v1p5_lookahead_0p8_depot_outlands_fence docs
cp -r ./debug_out/routes/farm_seed_1_120m2_depot_outlands_rs15m_turn2p3m docs
#post_process
cd docs/short_route_4_r2p3_v1p5_lookahead_0p8_depot_outlands_fence
ffmpeg -i depot_front.mp4 -c:v libx264 -crf 28 -preset slow -pix_fmt yuv420p -movflags +faststart -an depot_front_crf28.mp4
ffmpeg -i depot_follow.mp4 -c:v libx264 -crf 28 -preset slow -pix_fmt yuv420p -movflags +faststart -an depot_follow_crf28.mp4
rm docs/short_route_4_r2p3_v1p5_lookahead_0p8_depot_outlands_fence/depot_front.mp4
rm docs/short_route_4_r2p3_v1p5_lookahead_0p8_depot_outlands_fence/depot_follow.mp4
