# 壓力測試結果

110 / 110 個場景；每個 90 s。標記：**C** 碰撞、**P** 永久停住、**N** 兩車 < 0.15 m 或離牆 < 0.05 m

| 場景 | 超車 | 開始超車 | 碰撞 | 最小兩車 m | 最小離牆 後/前 m | 後車最高 m/s | 最長停車 s | 放棄 / 註記 | 不信任 | 標記 | strategy.py mtime |
|---|---|---|---|---|---|---|---|---|---|---|---|
| grid_L0.2_E1.0 | 2 | 2 | - | 0.291 | 0.075/0.175 | 1.0 | 0.0 | lane_blocked:predicted_wall_clearance×1 | lead_off_line×2, lead_speed_unsteady×1 | - | 2026-12-10 23:02:05 |
| grid_L0.2_E1.4 | 1 | 2 | - | 0.262 | 0.046/0.175 | 1.2 | 2.05 | recover×4 | lead_off_line×1, lead_speed_unsteady×1 | N | 2026-12-10 23:02:05 |
| grid_L0.2_E1.8 | 2 | 2 | - | 0.293 | 0.075/0.175 | 1.2 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:02:05 |
| grid_L0.3_E1.0 | 1 | 1 | - | 0.271 | 0.125/0.175 | 1.0 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:06:51 |
| grid_L0.3_E1.4 | 1 | 1 | - | 0.285 | 0.075/0.155 | 1.2 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:06:51 |
| grid_L0.3_E1.8 | 0 | 3 | - | 0.395 | 0.025/0.175 | 1.4 | 0.7 | recover×5 | lead_off_line×1, lead_speed_unsteady×1 | N | 2026-12-10 23:06:51 |
| grid_L0.4_E1.0 | 0 | 0 | - | 0.555 | 0.181/0.155 | 1.0 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:06:51 |
| grid_L0.4_E1.4 | 0 | 1 | - | 0.314 | 0.075/0.133 | 1.4 | 0.25 | recover×1 | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:06:51 |
| grid_L0.4_E1.8 | 0 | 2 | - | 0.363 | 0.025/0.175 | 1.79 | 0.4 | recover×4 | lead_off_line×1, lead_speed_unsteady×1 | N | 2026-12-10 23:06:51 |
| grid_L0.5_E1.0 | 0 | 0 | - | 0.559 | 0.181/0.125 | 1.0 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:07:29 |
| grid_L0.5_E1.4 | 0 | 0 | - | 0.554 | 0.199/0.125 | 1.0 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:07:29 |
| grid_L0.5_E1.8 | 4 | 4 | - | 0.252 | 0.075/0.125 | 1.8 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:07:29 |
| grid_L0.6_E1.0 | 0 | 0 | - | 0.546 | 0.175/0.125 | 1.0 | 0.0 | - | lead_off_line×2, lead_speed_unsteady×1 | - | 2026-12-10 23:07:29 |
| grid_L0.6_E1.4 | 0 | 0 | - | 0.541 | 0.175/0.125 | 1.0 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:07:29 |
| grid_L0.6_E1.8 | 0 | 0 | - | 0.568 | 0.181/0.125 | 1.0 | 0.0 | - | lead_off_line×2, lead_speed_unsteady×1 | - | 2026-12-10 23:07:29 |
| grid_L0.7_E1.0 | 0 | 0 | - | 0.547 | 0.199/0.125 | 1.0 | 0.0 | - | lead_off_line×2, lead_speed_unsteady×1 | - | 2026-12-10 23:07:29 |
| grid_L0.7_E1.4 | 0 | 0 | - | 0.53 | 0.175/0.125 | 1.0 | 0.0 | - | lead_off_line×2, lead_speed_unsteady×1 | - | 2026-12-10 23:07:29 |
| grid_L0.7_E1.8 | 0 | 0 | - | 0.54 | 0.181/0.125 | 1.0 | 0.0 | - | lead_off_line×3, lead_speed_unsteady×1 | - | 2026-12-10 23:07:29 |
| seed2_s5_g1.2_L0.3_E1.0 | 3 | 3 | - | 0.27 | 0.075/0.155 | 1.0 | 0.0 | - | lead_speed_unsteady×1 | - | 2026-12-10 23:07:29 |
| seed3_s7.5_g2.5_L0.3_E1.0 | 3 | 3 | - | 0.287 | 0.075/0.125 | 1.0 | 0.0 | - | lead_speed_unsteady×1 | - | 2026-12-10 23:07:29 |
| seed4_s0.5_g1.6_L0.3_E1.0 | 2 | 2 | - | 0.293 | 0.087/0.125 | 1.0 | 0.0 | - | lead_off_line×2, lead_speed_unsteady×1 | - | 2026-12-10 23:07:29 |
| locnoise_lead_L0.3_E1.0 | 2 | 3 | - | 0.154 | 0.075/0.125 | 1.0 | 0.0 | - | lead_off_line×6, lead_speed_unsteady×1 | - | 2026-12-10 23:07:29 |
| locnoise_ego_L0.3_E1.0 | 0 | 2 | ego 撞牆 | 0.119 | -0.025/0.175 | 1.0 | 31.5 (永久) | lane_blocked:predicted_wall_clearance×2, recover×3 | lead_off_line×1, lead_speed_unsteady×1 | CPN | 2026-12-10 23:07:29 |
| locbias_lead_L0.3_E1.0 | 3 | 3 | - | 0.326 | 0.087/0.075 | 1.0 | 0.0 | - | lead_off_line×4, lead_speed_unsteady×1 | - | 2026-12-10 23:07:29 |
| locbias_ego_L0.3_E1.0 | 2 | 3 | - | 0.237 | 0.087/0.125 | 1.0 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:07:29 |
| slowservo_ego_L0.3_E1.0 | 0 | 3 | - | 0.41 | 0.025/0.125 | 1.0 | 0.5 | recover×10 | lead_off_line×1, lead_speed_unsteady×1 | N | 2026-12-10 23:07:29 |
| slowmotor_ego_L0.3_E1.0 | 2 | 3 | - | 0.256 | 0.075/0.175 | 1.0 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:07:29 |
| egofast8_L0.3_E1.0 | 2 | 3 | - | 0.265 | 0.087/0.125 | 1.08 | 0.0 | - | lead_off_line×2, lead_speed_unsteady×1 | - | 2026-12-10 23:07:29 |
| egoslow8_L0.3_E1.0 | 2 | 3 | - | 0.29 | 0.075/0.175 | 0.93 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:07:29 |
| leadfast10_L0.3_E1.0 | 1 | 1 | - | 0.277 | 0.075/0.175 | 1.0 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:16:44 |
| leadslow10_L0.3_E1.0 | 1 | 1 | - | 0.281 | 0.125/0.155 | 1.0 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:16:44 |
| leadspeedup_inpass_L0.3_E1.0 | 0 | 1 | - | 0.252 | 0.125/0.175 | 1.0 | 0.0 | pass_window_missed×1 | lead_off_line×1, lead_speed_unsteady×2 | - | 2026-12-10 23:07:29 |
| leadslowdown_inpass_L0.3_E1.0 | 1 | 1 | - | 0.309 | 0.075/0.133 | 1.0 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×2 | - | 2026-12-10 23:07:29 |
| leadspeedup_t30_L0.3_E1.0 | 0 | 0 | - | 0.561 | 0.181/0.125 | 1.0 | 0.0 | - | lead_off_line×2, lead_speed_unsteady×2 | - | 2026-12-10 23:19:32 |
| radioloss25_L0.3_E1.0 | 2 | 3 | - | 0.273 | 0.087/0.155 | 1.0 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:07:29 |
| outage2.5_inpass_L0.3_E1.0 | 1 | 3 | - | 0.291 | 0.075/0.175 | 1.0 | 3.35 | unreliable:lead_speed_unsteady×1, recover×2 | lead_off_line×1, lead_speed_unsteady×2 | - | 2026-12-10 23:07:29 |
| outage3_alongside_L0.3_E1.0 | 2 | 2 | - | 0.221 | 0.075/0.175 | 1.0 | 2.55 | lane_blocked:predicted_wall_clearance×1 | lead_off_line×1, lead_speed_unsteady×2 | - | 2026-12-10 23:10:09 |
| leadstop_approach_L0.3_E1.0 | 2 | 2 | - | 0.285 | 0.075/0.155 | 1.0 | 6.05 | - | lead_off_line×1, lead_speed_unsteady×3 | - | 2026-12-10 23:10:09 |
| leadstop_alongside_L0.3_E1.0 | 2 | 2 | - | 0.286 | 0.116/0.155 | 1.0 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×3 | - | 2026-12-10 23:10:09 |
| leadstop_perm_inpass_L0.3_E1.0 | 1 | 2 | - | 0.25 | 0.075/0.175 | 1.0 | 44.65 | - | lead_off_line×1, lead_speed_unsteady×2 | - | 2026-12-10 23:10:09 |
| leadstuck_alongside_L0.3_E1.0 | 1 | 1 | - | 0.309 | 0.125/0.175 | 1.0 | 32.5 (永久) | - | lead_off_line×1, lead_speed_unsteady×2, lead_pose_jump×1 | P | 2026-12-10 23:10:09 |
| seed2_s5_g1.2_L0.4_E1.4 | 4 | 4 | - | 0.282 | 0.075/0.175 | 1.4 | 0.0 | - | lead_speed_unsteady×1, lead_off_line×1 | - | 2026-12-10 23:10:09 |
| seed3_s7.5_g2.5_L0.4_E1.4 | 4 | 4 | - | 0.252 | 0.075/0.125 | 1.4 | 0.0 | - | lead_speed_unsteady×1 | - | 2026-12-10 23:10:09 |
| seed4_s0.5_g1.6_L0.4_E1.4 | 3 | 3 | - | 0.279 | 0.075/0.125 | 1.4 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:10:09 |
| locnoise_lead_L0.4_E1.4 | 1 | 3 | - | 0.288 | 0.046/0.075 | 1.4 | 0.0 | lane_blocked:predicted_wall_clearance×2, recover×1 | lead_off_line×7, lead_speed_unsteady×1 | N | 2026-12-10 23:10:09 |
| locnoise_ego_L0.4_E1.4 | 2 | 5 | - | 0.305 | 0.046/0.155 | 1.4 | 0.35 | lane_blocked:predicted_wall_clearance×3, recover×3 | lead_off_line×1, lead_speed_unsteady×1 | N | 2026-12-10 23:10:09 |
| locbias_lead_L0.4_E1.4 | 4 | 4 | - | 0.289 | 0.087/0.075 | 1.4 | 0.0 | - | lead_off_line×4, lead_speed_unsteady×1 | - | 2026-12-10 23:10:09 |
| locbias_ego_L0.4_E1.4 | 3 | 4 | - | 0.202 | 0.087/0.125 | 1.4 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:10:09 |
| slowservo_ego_L0.4_E1.4 | 2 | 4 | - | 0.214 | 0.025/0.125 | 1.4 | 0.05 | lane_blocked:predicted_wall_clearance×4, lane_blocked:predicted_pair_clearance×4, pass_window_missed×1 | lead_off_line×1, lead_speed_unsteady×1 | N | 2026-12-10 23:10:09 |
| slowmotor_ego_L0.4_E1.4 | 3 | 4 | - | 0.275 | 0.087/0.175 | 1.4 | 0.0 | - | lead_off_line×2, lead_speed_unsteady×1 | - | 2026-12-10 23:10:09 |
| egofast8_L0.4_E1.4 | 3 | 4 | - | 0.252 | 0.075/0.175 | 1.51 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:10:09 |
| egoslow8_L0.4_E1.4 | 3 | 4 | - | 0.265 | 0.075/0.125 | 1.3 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:10:09 |
| leadfast10_L0.4_E1.4 | 2 | 2 | - | 0.265 | 0.075/0.125 | 1.4 | 0.0 | lane_blocked:predicted_wall_clearance×1 | lead_off_line×2, lead_speed_unsteady×1 | - | 2026-12-10 23:16:44 |
| leadslow10_L0.4_E1.4 | 2 | 2 | - | 0.303 | 0.075/0.175 | 1.4 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:16:44 |
| leadspeedup_inpass_L0.4_E1.4 | 0 | 1 | - | 0.255 | 0.075/0.125 | 1.4 | 0.0 | lane_blocked:predicted_pair_clearance×3, unreliable:lead_off_line×1 | lead_off_line×2, lead_speed_unsteady×2 | - | 2026-12-10 23:10:09 |
| leadslowdown_inpass_L0.4_E1.4 | 2 | 2 | - | 0.282 | 0.075/0.175 | 1.4 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×2 | - | 2026-12-10 23:10:09 |
| leadspeedup_t30_L0.4_E1.4 | 1 | 1 | - | 0.299 | 0.075/0.125 | 1.4 | 0.0 | lane_blocked:predicted_wall_clearance×1 | lead_off_line×2, lead_speed_unsteady×2 | - | 2026-12-10 23:19:32 |
| radioloss25_L0.4_E1.4 | 3 | 4 | - | 0.281 | 0.075/0.155 | 1.4 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:10:09 |
| outage2.5_inpass_L0.4_E1.4 | 2 | 3 | - | 0.306 | 0.025/0.125 | 1.4 | 1.95 | recover×2 | lead_off_line×2, lead_speed_unsteady×2 | N | 2026-12-10 23:10:09 |
| outage3_alongside_L0.4_E1.4 | 3 | 3 | - | 0.26 | 0.075/0.125 | 1.4 | 2.45 | lane_blocked:predicted_wall_clearance×1 | lead_off_line×2, lead_speed_unsteady×2 | - | 2026-12-10 23:10:09 |
| leadstop_approach_L0.4_E1.4 | 3 | 3 | - | 0.305 | 0.025/0.125 | 1.4 | 6.15 | lane_blocked:predicted_wall_clearance×1 | lead_off_line×2, lead_speed_unsteady×3 | N | 2026-12-10 23:13:01 |
| leadstop_alongside_L0.4_E1.4 | 3 | 3 | - | 0.301 | 0.075/0.175 | 1.4 | 0.0 | lane_blocked:predicted_wall_clearance×1 | lead_off_line×1, lead_speed_unsteady×3 | - | 2026-12-10 23:13:01 |
| leadstop_perm_inpass_L0.4_E1.4 | 1 | 1 | - | 0.3 | 0.075/0.155 | 1.4 | 26.55 (永久) | lane_blocked:predicted_wall_clearance×1 | lead_off_line×1, lead_speed_unsteady×2 | P | 2026-12-10 23:13:01 |
| leadstuck_alongside_L0.4_E1.4 | 1 | 1 | - | 0.324 | 0.075/0.175 | 1.4 | 52.9 (永久) | - | lead_off_line×1, lead_speed_unsteady×3, lead_pose_jump×2 | P | 2026-12-10 23:13:01 |
| seed2_s5_g1.2_L0.5_E1.8 | 3 | 3 | - | 0.261 | 0.025/0.133 | 1.8 | 0.0 | lane_blocked:predicted_wall_clearance×2 | lead_speed_unsteady×1 | N | 2026-12-10 23:13:01 |
| seed3_s7.5_g2.5_L0.5_E1.8 | 2 | 2 | - | 0.277 | 0.025/0.125 | 1.79 | 0.0 | lane_blocked:predicted_wall_clearance×2 | lead_speed_unsteady×1, lead_off_line×1 | N | 2026-12-10 23:13:01 |
| seed4_s0.5_g1.6_L0.5_E1.8 | 3 | 3 | - | 0.232 | 0.046/0.125 | 1.8 | 0.0 | lane_blocked:predicted_wall_clearance×2, lane_blocked:predicted_pair_clearance×1 | lead_off_line×1, lead_speed_unsteady×1 | N | 2026-12-10 23:13:01 |
| locnoise_lead_L0.5_E1.8 | 0 | 0 | - | 0.511 | 0.181/0.075 | 1.0 | 0.0 | - | lead_off_line×8, lead_speed_unsteady×1 | - | 2026-12-10 23:13:01 |
| locnoise_ego_L0.5_E1.8 | 0 | 0 | - | 0.474 | 0.125/0.125 | 1.0 | 0.0 | - | lead_off_line×2, lead_speed_unsteady×1 | - | 2026-12-10 23:13:01 |
| locbias_lead_L0.5_E1.8 | 2 | 2 | - | 0.326 | 0.075/0.075 | 1.8 | 0.0 | lane_blocked:predicted_wall_clearance×1 | lead_off_line×5, lead_speed_unsteady×1 | - | 2026-12-10 23:13:01 |
| locbias_ego_L0.5_E1.8 | 3 | 3 | - | 0.193 | 0.087/0.125 | 1.8 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:13:01 |
| slowservo_ego_L0.5_E1.8 | 0 | 1 | ego 撞牆 | 0.348 | -0.025/0.125 | 1.79 | 52.45 (永久) | lane_blocked:predicted_wall_clearance×1 | lead_off_line×1, lead_speed_unsteady×1 | CPN | 2026-12-10 23:13:01 |
| slowmotor_ego_L0.5_E1.8 | 1 | 2 | - | 0.272 | 0.125/0.125 | 1.78 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:13:01 |
| egofast8_L0.5_E1.8 | 4 | 4 | - | 0.254 | 0.025/0.125 | 1.94 | 0.0 | lane_blocked:predicted_wall_clearance×1 | lead_off_line×2, lead_speed_unsteady×1 | N | 2026-12-10 23:13:01 |
| egoslow8_L0.5_E1.8 | 1 | 2 | - | 0.093 | 0.075/0.125 | 1.67 | 1.2 | lane_blocked:predicted_wall_clearance×1, lane_blocked:predicted_pair_clearance×1, pass_window_missed×1 | lead_off_line×1, lead_speed_unsteady×1 | N | 2026-12-10 23:13:01 |
| leadfast10_L0.5_E1.8 | 0 | 0 | - | 0.616 | 0.199/0.125 | 1.0 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:16:44 |
| leadslow10_L0.5_E1.8 | 0 | 0 | - | 0.484 | 0.175/0.125 | 1.0 | 0.0 | - | lead_off_line×2, lead_speed_unsteady×1 | - | 2026-12-10 23:16:44 |
| leadspeedup_inpass_L0.5_E1.8 | 0 | 1 | - | 0.274 | 0.087/0.125 | 1.8 | 0.0 | lane_blocked:predicted_pair_clearance×1, unreliable:lead_speed_unsteady×1 | lead_off_line×1, lead_speed_unsteady×2 | - | 2026-12-10 23:13:01 |
| leadslowdown_inpass_L0.5_E1.8 | 3 | 3 | - | 0.251 | 0.075/0.125 | 1.8 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×2 | - | 2026-12-10 23:13:01 |
| leadspeedup_t30_L0.5_E1.8 | 0 | 0 | - | 0.557 | 0.175/0.125 | 1.0 | 0.0 | - | lead_off_line×2, lead_speed_unsteady×2 | - | 2026-12-10 23:19:32 |
| radioloss25_L0.5_E1.8 | 2 | 2 | - | 0.247 | 0.075/0.125 | 1.8 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:13:01 |
| outage2.5_inpass_L0.5_E1.8 | 1 | 2 | - | 0.279 | 0.025/0.125 | 1.8 | 10.25 | recover×5 | lead_off_line×1, lead_speed_unsteady×2 | N | 2026-12-10 23:13:01 |
| outage3_alongside_L0.5_E1.8 | 3 | 3 | - | 0.25 | 0.075/0.125 | 1.8 | 2.35 | lane_blocked:predicted_wall_clearance×1 | lead_off_line×1, lead_speed_unsteady×2 | - | 2026-12-10 23:13:01 |
| leadstop_approach_L0.5_E1.8 | 1 | 1 | - | 0.281 | 0.025/0.155 | 1.8 | 6.15 | lane_blocked:predicted_wall_clearance×1 | lead_off_line×1, lead_speed_unsteady×3 | N | 2026-12-10 23:13:01 |
| leadstop_alongside_L0.5_E1.8 | 3 | 3 | - | 0.253 | 0.046/0.125 | 1.8 | 0.0 | lane_blocked:predicted_wall_clearance×1 | lead_off_line×1, lead_speed_unsteady×3 | N | 2026-12-10 23:13:01 |
| leadstop_perm_inpass_L0.5_E1.8 | 0 | 0 | - | 0.542 | 0.199/0.125 | 1.0 | 0.0 | - | lead_off_line×2, lead_speed_unsteady×1 | - | 2026-12-10 23:13:01 |
| leadstuck_alongside_L0.5_E1.8 | 1 | 1 | - | 0.253 | 0.087/0.125 | 1.8 | 41.8 (永久) | - | lead_off_line×1, lead_speed_unsteady×3, lead_pose_jump×2 | P | 2026-12-10 23:13:01 |
| seed2_s5_g1.2_L0.6_E1.8 | 0 | 0 | - | 0.555 | 0.199/0.125 | 1.0 | 0.0 | - | lead_speed_unsteady×1 | - | 2026-12-10 23:13:01 |
| seed3_s7.5_g2.5_L0.6_E1.8 | 0 | 0 | - | 0.526 | 0.175/0.125 | 1.0 | 0.0 | - | lead_speed_unsteady×1, lead_off_line×3 | - | 2026-12-10 23:13:01 |
| seed4_s0.5_g1.6_L0.6_E1.8 | 0 | 0 | - | 0.538 | 0.181/0.125 | 1.0 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:13:01 |
| locnoise_lead_L0.6_E1.8 | 0 | 0 | - | 0.511 | 0.181/0.087 | 1.0 | 0.0 | - | lead_off_line×6, lead_speed_unsteady×1 | - | 2026-12-10 23:13:01 |
| locnoise_ego_L0.6_E1.8 | 0 | 0 | - | 0.461 | 0.125/0.133 | 1.0 | 0.0 | - | lead_off_line×2, lead_speed_unsteady×1 | - | 2026-12-10 23:13:01 |
| locbias_lead_L0.6_E1.8 | 0 | 0 | - | 0.528 | 0.181/0.075 | 1.0 | 0.0 | - | lead_off_line×6, lead_speed_unsteady×1 | - | 2026-12-10 23:13:01 |
| locbias_ego_L0.6_E1.8 | 0 | 0 | - | 0.47 | 0.087/0.125 | 1.0 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:13:01 |
| slowservo_ego_L0.6_E1.8 | 0 | 0 | - | 0.528 | 0.175/0.125 | 1.0 | 0.0 | - | lead_off_line×2, lead_speed_unsteady×1 | - | 2026-12-10 23:16:44 |
| slowmotor_ego_L0.6_E1.8 | 0 | 0 | - | 0.547 | 0.181/0.125 | 1.0 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:16:44 |
| egofast8_L0.6_E1.8 | 0 | 0 | - | 0.506 | 0.181/0.125 | 1.08 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:16:44 |
| egoslow8_L0.6_E1.8 | 0 | 0 | - | 0.601 | 0.175/0.125 | 0.93 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:16:44 |
| leadfast10_L0.6_E1.8 | 0 | 0 | - | 0.626 | 0.181/0.125 | 1.0 | 0.0 | - | lead_off_line×2, lead_speed_unsteady×1 | - | 2026-12-10 23:16:44 |
| leadslow10_L0.6_E1.8 | 0 | 0 | - | 0.472 | 0.199/0.125 | 1.0 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:16:44 |
| leadspeedup_inpass_L0.6_E1.8 | 0 | 0 | - | 0.565 | 0.181/0.125 | 1.0 | 0.0 | - | lead_off_line×3, lead_speed_unsteady×1 | - | 2026-12-10 23:16:44 |
| leadslowdown_inpass_L0.6_E1.8 | 0 | 0 | - | 0.53 | 0.181/0.125 | 1.0 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:16:44 |
| leadspeedup_t30_L0.6_E1.8 | 0 | 0 | - | 0.386 | 0.181/0.125 | 1.0 | 0.0 | - | lead_off_line×2, lead_speed_unsteady×2 | - | 2026-12-10 23:19:32 |
| radioloss25_L0.6_E1.8 | 0 | 0 | - | 0.544 | 0.181/0.125 | 1.0 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:16:44 |
| outage2.5_inpass_L0.6_E1.8 | 0 | 0 | - | 0.538 | 0.181/0.125 | 1.0 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:16:44 |
| outage3_alongside_L0.6_E1.8 | 0 | 0 | - | 0.554 | 0.175/0.125 | 1.0 | 0.0 | - | lead_off_line×2, lead_speed_unsteady×1 | - | 2026-12-10 23:16:44 |
| leadstop_approach_L0.6_E1.8 | 0 | 0 | - | 0.466 | 0.175/0.155 | 1.0 | 6.2 | - | lead_off_line×2, lead_speed_unsteady×3 | - | 2026-12-10 23:16:44 |
| leadstop_alongside_L0.6_E1.8 | 0 | 0 | - | 0.532 | 0.181/0.125 | 1.0 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:16:44 |
| leadstop_perm_inpass_L0.6_E1.8 | 0 | 0 | - | 0.516 | 0.175/0.125 | 1.0 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:16:44 |
| leadstuck_alongside_L0.6_E1.8 | 0 | 0 | - | 0.56 | 0.181/0.125 | 1.0 | 0.0 | - | lead_off_line×1, lead_speed_unsteady×1 | - | 2026-12-10 23:16:44 |

## 事件

- grid_L0.2_E1.4 t=86.25~86.25 ['ego_wall'] min_pair=0.42 ego={'s': 9.59, 'd': 0.299, 'v': 1.2, 'steer': -0.205, 'wall': 0.046} lead={'s': 0.41, 'd': -0.251, 'v': 0.2, 'steer': -0.031, 'wall': 0.175}
- grid_L0.3_E1.8 t=89.5~90.0 ['ego_wall'] min_pair=0.438 ego={'s': 9.77, 'd': 0.332, 'v': 1.4, 'steer': -0.263, 'wall': 0.025} lead={'s': 0.66, 'd': -0.259, 'v': 0.3, 'steer': -0.007, 'wall': 0.175}
- grid_L0.4_E1.8 t=44.8~44.9 ['ego_wall'] min_pair=0.508 ego={'s': 9.59, 'd': 0.302, 'v': 1.76, 'steer': -0.158, 'wall': 0.046} lead={'s': 0.57, 'd': -0.277, 'v': 0.4, 'steer': -0.078, 'wall': 0.175}
- grid_L0.4_E1.8 t=67.4~67.4 ['ego_wall'] min_pair=0.483 ego={'s': 9.79, 'd': 0.348, 'v': 1.48, 'steer': -0.278, 'wall': 0.025} lead={'s': 0.63, 'd': -0.259, 'v': 0.4, 'steer': -0.079, 'wall': 0.175}
- locnoise_ego_L0.3_E1.0 t=57.85~90.0 ['ego_wall', 'pair'] min_pair=0.119 ego={'s': 9.54, 'd': 0.443, 'v': 0.0, 'steer': 0.06, 'wall': -0.025} lead={'s': 9.11, 'd': -0.087, 'v': 0.3, 'steer': -0.412, 'wall': 0.267}
- slowservo_ego_L0.3_E1.0 t=27.55~27.95 ['ego_wall'] min_pair=0.411 ego={'s': 9.36, 'd': 0.268, 'v': 1.0, 'steer': -0.179, 'wall': 0.046} lead={'s': 0.26, 'd': -0.251, 'v': 0.3, 'steer': 0.041, 'wall': 0.175}
- slowservo_ego_L0.3_E1.0 t=28.8~29.05 ['ego_wall'] min_pair=0.525 ego={'s': 9.71, 'd': 0.363, 'v': 0.29, 'steer': -0.276, 'wall': 0.025} lead={'s': 0.66, 'd': -0.266, 'v': 0.3, 'steer': -0.056, 'wall': 0.175}
- slowservo_ego_L0.3_E1.0 t=58.55~60.65 ['ego_wall'] min_pair=0.449 ego={'s': 9.78, 'd': 0.341, 'v': 0.5, 'steer': -0.293, 'wall': 0.025} lead={'s': 0.52, 'd': -0.281, 'v': 0.3, 'steer': -0.034, 'wall': 0.175}
- locnoise_lead_L0.4_E1.4 t=44.3~44.3 ['ego_wall'] min_pair=0.551 ego={'s': 9.6, 'd': 0.318, 'v': 1.4, 'steer': -0.263, 'wall': 0.046} lead={'s': 0.55, 'd': -0.286, 'v': 0.4, 'steer': -0.177, 'wall': 0.175}
- locnoise_ego_L0.4_E1.4 t=21.45~21.6 ['ego_wall'] min_pair=0.365 ego={'s': 9.56, 'd': 0.33, 'v': 1.4, 'steer': -0.172, 'wall': 0.046} lead={'s': 0.26, 'd': -0.253, 'v': 0.4, 'steer': 0.034, 'wall': 0.175}
- locnoise_ego_L0.4_E1.4 t=66.65~66.65 ['ego_wall'] min_pair=0.391 ego={'s': 9.56, 'd': 0.324, 'v': 1.4, 'steer': -0.151, 'wall': 0.046} lead={'s': 0.28, 'd': -0.259, 'v': 0.4, 'steer': 0.045, 'wall': 0.175}
- slowservo_ego_L0.4_E1.4 t=44.2~44.35 ['ego_wall'] min_pair=0.387 ego={'s': 9.55, 'd': 0.323, 'v': 1.4, 'steer': -0.193, 'wall': 0.046} lead={'s': 0.28, 'd': -0.259, 'v': 0.4, 'steer': 0.041, 'wall': 0.175}
- slowservo_ego_L0.4_E1.4 t=67.2~67.35 ['ego_wall'] min_pair=0.416 ego={'s': 9.57, 'd': 0.315, 'v': 1.4, 'steer': -0.193, 'wall': 0.046} lead={'s': 0.38, 'd': -0.261, 'v': 0.4, 'steer': 0.033, 'wall': 0.175}
- slowservo_ego_L0.4_E1.4 t=89.9~90.0 ['ego_wall'] min_pair=0.441 ego={'s': 9.56, 'd': 0.312, 'v': 1.4, 'steer': -0.154, 'wall': 0.025} lead={'s': 0.38, 'd': -0.246, 'v': 0.4, 'steer': 0.029, 'wall': 0.175}
- outage2.5_inpass_L0.4_E1.4 t=26.05~26.3 ['ego_wall'] min_pair=0.592 ego={'s': 9.73, 'd': 0.352, 'v': 0.25, 'steer': -0.311, 'wall': 0.025} lead={'s': 0.76, 'd': -0.282, 'v': 0.37, 'steer': -0.064, 'wall': 0.181}
- leadstop_approach_L0.4_E1.4 t=28.5~28.7 ['ego_wall'] min_pair=0.381 ego={'s': 9.8, 'd': 0.34, 'v': 1.4, 'steer': -0.104, 'wall': 0.046} lead={'s': 0.39, 'd': -0.268, 'v': 0.4, 'steer': -0.019, 'wall': 0.175}
- seed2_s5_g1.2_L0.5_E1.8 t=48.95~48.95 ['ego_wall'] min_pair=0.384 ego={'s': 0.14, 'd': 0.384, 'v': 1.69, 'steer': -0.252, 'wall': 0.025} lead={'s': 0.54, 'd': -0.257, 'v': 0.5, 'steer': -0.067, 'wall': 0.175}
- seed3_s7.5_g2.5_L0.5_E1.8 t=81.0~81.05 ['ego_wall'] min_pair=0.416 ego={'s': 0.12, 'd': 0.39, 'v': 1.73, 'steer': -0.215, 'wall': 0.025} lead={'s': 0.5, 'd': -0.295, 'v': 0.5, 'steer': -0.047, 'wall': 0.155}
- seed4_s0.5_g1.6_L0.5_E1.8 t=75.55~75.55 ['ego_wall'] min_pair=0.412 ego={'s': 0.18, 'd': 0.377, 'v': 1.69, 'steer': -0.235, 'wall': 0.046} lead={'s': 0.57, 'd': -0.301, 'v': 0.5, 'steer': -0.041, 'wall': 0.175}
- slowservo_ego_L0.5_E1.8 t=36.85~90.0 ['ego_wall'] min_pair=0.429 ego={'s': 0.13, 'd': 0.391, 'v': 1.73, 'steer': -0.013, 'wall': 0.025} lead={'s': 0.59, 'd': -0.286, 'v': 0.5, 'steer': -0.06, 'wall': 0.175}
- egofast8_L0.5_E1.8 t=18.1~18.25 ['ego_wall'] min_pair=0.382 ego={'s': 9.82, 'd': 0.337, 'v': 1.92, 'steer': -0.096, 'wall': 0.046} lead={'s': 0.4, 'd': -0.275, 'v': 0.5, 'steer': -0.006, 'wall': 0.175}
- egoslow8_L0.5_E1.8 t=21.15~22.0 ['pair'] min_pair=0.093 ego={'s': 2.56, 'd': 0.359, 'v': 0.0, 'steer': 0.06, 'wall': 0.611} lead={'s': 2.3, 'd': -0.084, 'v': 0.5, 'steer': -0.42, 'wall': 0.781}
- outage2.5_inpass_L0.5_E1.8 t=18.55~37.15 ['ego_wall'] min_pair=0.395 ego={'s': 0.16, 'd': 0.365, 'v': 0.71, 'steer': 0.058, 'wall': 0.025} lead={'s': 0.66, 'd': -0.262, 'v': 0.43, 'steer': -0.049, 'wall': 0.181}
- leadstop_approach_L0.5_E1.8 t=43.35~43.55 ['ego_wall'] min_pair=0.363 ego={'s': 9.82, 'd': 0.338, 'v': 1.76, 'steer': -0.06, 'wall': 0.046} lead={'s': 0.42, 'd': -0.247, 'v': 0.5, 'steer': -0.031, 'wall': 0.175}
- leadstop_alongside_L0.5_E1.8 t=18.3~18.3 ['ego_wall'] min_pair=0.429 ego={'s': 9.81, 'd': 0.351, 'v': 1.74, 'steer': -0.137, 'wall': 0.046} lead={'s': 0.56, 'd': -0.265, 'v': 0.5, 'steer': -0.053, 'wall': 0.175}
