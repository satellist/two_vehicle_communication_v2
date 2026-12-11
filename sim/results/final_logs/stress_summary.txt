# 壓力測試結果

92 / 110 個場景；每個 90 s。標記：**C** 碰撞、**P** 永久停住、**N** 兩車 < 0.15 m 或離牆 < 0.05 m

| 場景 | 超車 | 開始超車 | 碰撞 | 最小兩車 m | 最小離牆 後/前 m | 後車最高 m/s | 最長停車 s | 放棄 / 註記 | 不信任 | 標記 | strategy.py mtime |
|---|---|---|---|---|---|---|---|---|---|---|---|
| seed2_s5_g1.2_L0.3_E1.0 | 2 | 2 | - | 0.226 | 0.125/0.155 | 1.0 | 0.0 | - | lead_stopped×1, lead_speed_unsteady×1, lead_off_line×1 | - | 2026-12-11 04:00:25 |
| seed3_s7.5_g2.5_L0.3_E1.0 | 2 | 2 | - | 0.241 | 0.133/0.155 | 1.0 | 0.0 | - | lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| seed4_s0.5_g1.6_L0.3_E1.0 | 1 | 1 | - | 0.26 | 0.175/0.155 | 1.0 | 0.0 | - | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| locnoise_lead_L0.3_E1.0 | 1 | 2 | - | 0.225 | 0.125/0.125 | 1.0 | 0.0 | lane_blocked:predicted_pair_clearance×1 | lead_off_line×7, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| locnoise_ego_L0.3_E1.0 | 1 | 1 | - | 0.305 | 0.125/0.175 | 1.0 | 0.0 | - | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| locbias_lead_L0.3_E1.0 | 1 | 1 | - | 0.283 | 0.155/0.075 | 1.0 | 0.0 | - | lead_off_line×5, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| locbias_ego_L0.3_E1.0 | 1 | 1 | - | 0.207 | 0.087/0.175 | 1.0 | 0.0 | - | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| slowservo_ego_L0.3_E1.0 | 1 | 1 | - | 0.221 | 0.133/0.175 | 1.0 | 0.0 | - | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| slowmotor_ego_L0.3_E1.0 | 1 | 1 | - | 0.299 | 0.133/0.175 | 1.0 | 0.0 | - | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| egofast8_L0.3_E1.0 | 1 | 1 | - | 0.27 | 0.133/0.175 | 1.08 | 0.0 | - | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| egoslow8_L0.3_E1.0 | 2 | 2 | - | 0.213 | 0.133/0.175 | 0.93 | 0.0 | - | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| leadfast10_L0.3_E1.0 | 0 | 0 | - | 0.563 | 0.175/0.175 | 1.0 | 0.0 | - | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| leadslow10_L0.3_E1.0 | 1 | 1 | - | 0.275 | 0.125/0.175 | 1.0 | 0.0 | - | lead_off_line×3, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| leadspeedup_inpass_L0.3_E1.0 | 0 | 1 | - | 0.2 | 0.133/0.175 | 1.0 | 0.0 | lane_blocked:predicted_pair_clearance×1, keep_side×1, pass_window_missed×1 | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×2 | - | 2026-12-11 04:00:25 |
| leadslowdown_inpass_L0.3_E1.0 | 1 | 1 | - | 0.269 | 0.133/0.175 | 1.0 | 0.0 | - | lead_off_line×2, lead_stopped×2, lead_speed_unsteady×2 | - | 2026-12-11 04:00:25 |
| leadspeedup_t30_L0.3_E1.0 | 1 | 1 | - | 0.281 | 0.133/0.125 | 1.0 | 0.0 | - | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×2 | - | 2026-12-11 04:00:25 |
| radioloss25_L0.3_E1.0 | 1 | 1 | - | 0.28 | 0.133/0.175 | 1.0 | 0.0 | - | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| outage2.5_inpass_L0.3_E1.0 | 1 | 2 | - | 0.24 | 0.125/0.175 | 1.0 | 3.95 | - | lead_off_line×3, lead_stopped×2, lead_speed_unsteady×2 | - | 2026-12-11 04:00:25 |
| outage3_alongside_L0.3_E1.0 | 1 | 1 | - | 0.267 | 0.133/0.175 | 1.0 | 2.45 | - | lead_off_line×3, lead_stopped×2, lead_speed_unsteady×2 | - | 2026-12-11 04:00:25 |
| leadstop_approach_L0.3_E1.0 | 1 | 1 | - | 0.24 | 0.155/0.175 | 1.0 | 6.2 | - | lead_off_line×2, lead_stopped×2, lead_speed_unsteady×3 | - | 2026-12-11 04:00:25 |
| leadstop_alongside_L0.3_E1.0 | 1 | 1 | - | 0.281 | 0.133/0.175 | 1.0 | 0.0 | - | lead_off_line×2, lead_stopped×2, lead_speed_unsteady×3 | - | 2026-12-11 04:00:25 |
| leadstop_perm_inpass_L0.3_E1.0 | 1 | 1 | - | 0.233 | 0.133/0.175 | 1.0 | 41.9 (永久) | lane_blocked:predicted_pair_clearance×1 | lead_off_line×2, lead_stopped×2, lead_speed_unsteady×2 | P | 2026-12-11 04:00:25 |
| leadstuck_alongside_L0.3_E1.0 | 1 | 1 | - | 0.281 | 0.133/0.175 | 1.0 | 41.2 (永久) | - | lead_off_line×2, lead_stopped×2, lead_speed_unsteady×3, lead_pose_jump×2 | P | 2026-12-11 04:00:25 |
| seed2_s5_g1.2_L0.4_E1.4 | 4 | 4 | - | 0.232 | 0.125/0.175 | 1.4 | 0.0 | - | lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| seed3_s7.5_g2.5_L0.4_E1.4 | 2 | 2 | - | 0.239 | 0.125/0.155 | 1.4 | 0.0 | - | lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| seed4_s0.5_g1.6_L0.4_E1.4 | 2 | 2 | - | 0.222 | 0.133/0.155 | 1.4 | 0.0 | - | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| locnoise_lead_L0.4_E1.4 | 1 | 1 | - | 0.225 | 0.133/0.075 | 1.4 | 45.35 (永久) | - | lead_off_line×2, lead_stopped×2, lead_speed_unsteady×2 | P | 2026-12-11 04:00:25 |
| locnoise_ego_L0.4_E1.4 | 2 | 5 | - | 0.162 | 0.075/0.155 | 1.4 | 0.0 | lane_blocked:predicted_pair_clearance×1, lane_blocked:predicted_wall_clearance×2 | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| locbias_lead_L0.4_E1.4 | 2 | 2 | - | 0.308 | 0.155/0.075 | 1.4 | 0.0 | - | lead_off_line×3, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| locbias_ego_L0.4_E1.4 | 2 | 3 | - | 0.15 | 0.087/0.155 | 1.4 | 0.0 | - | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| slowservo_ego_L0.4_E1.4 | 2 | 7 | - | 0.195 | 0.025/0.155 | 1.4 | 2.05 | lane_blocked:predicted_wall_clearance×3, recover×11 | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×1 | N | 2026-12-11 04:00:25 |
| slowmotor_ego_L0.4_E1.4 | 3 | 4 | - | 0.215 | 0.125/0.155 | 1.4 | 0.0 | - | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| egofast8_L0.4_E1.4 | 2 | 3 | - | 0.221 | 0.125/0.155 | 1.51 | 0.0 | - | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| egoslow8_L0.4_E1.4 | 3 | 4 | - | 0.216 | 0.125/0.155 | 1.3 | 0.0 | - | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| leadfast10_L0.4_E1.4 | 4 | 4 | - | 0.22 | 0.155/0.175 | 1.4 | 0.0 | - | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| leadslow10_L0.4_E1.4 | 2 | 2 | - | 0.239 | 0.116/0.175 | 1.4 | 0.0 | - | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| leadspeedup_inpass_L0.4_E1.4 | 0 | 1 | - | 0.212 | 0.175/0.175 | 1.4 | 0.15 | lane_blocked:predicted_pair_clearance×2, pass_window_missed×1 | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×2 | - | 2026-12-11 04:00:25 |
| leadslowdown_inpass_L0.4_E1.4 | 2 | 2 | - | 0.23 | 0.133/0.175 | 1.4 | 0.0 | - | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×2 | - | 2026-12-11 04:00:25 |
| leadspeedup_t30_L0.4_E1.4 | 1 | 1 | - | 0.238 | 0.175/0.175 | 1.4 | 0.0 | - | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×2 | - | 2026-12-11 04:00:25 |
| radioloss25_L0.4_E1.4 | 2 | 3 | - | 0.215 | 0.133/0.155 | 1.4 | 0.0 | - | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| outage2.5_inpass_L0.4_E1.4 | 2 | 3 | - | 0.23 | 0.133/0.175 | 1.4 | 4.05 | - | lead_off_line×3, lead_stopped×2, lead_speed_unsteady×2 | - | 2026-12-11 04:00:25 |
| outage3_alongside_L0.4_E1.4 | 3 | 3 | - | 0.233 | 0.125/0.175 | 1.4 | 2.35 | - | lead_off_line×2, lead_stopped×2, lead_speed_unsteady×2 | - | 2026-12-11 04:00:25 |
| leadstop_approach_L0.4_E1.4 | 3 | 3 | - | 0.215 | 0.125/0.175 | 1.4 | 6.15 | - | lead_off_line×2, lead_stopped×2, lead_speed_unsteady×3 | - | 2026-12-11 04:00:25 |
| leadstop_alongside_L0.4_E1.4 | 3 | 3 | - | 0.206 | 0.175/0.175 | 1.4 | 0.0 | - | lead_off_line×2, lead_stopped×2, lead_speed_unsteady×3 | - | 2026-12-11 04:00:25 |
| leadstop_perm_inpass_L0.4_E1.4 | 1 | 1 | - | 0.208 | 0.175/0.175 | 1.4 | 51.8 (永久) | - | lead_off_line×2, lead_stopped×2, lead_speed_unsteady×2 | P | 2026-12-11 04:00:25 |
| leadstuck_alongside_L0.4_E1.4 | 1 | 1 | - | 0.238 | 0.175/0.175 | 1.4 | 51.8 (永久) | - | lead_off_line×2, lead_stopped×2, lead_speed_unsteady×3, lead_pose_jump×2 | P | 2026-12-11 04:00:25 |
| seed2_s5_g1.2_L0.5_E1.8 | 0 | 0 | - | 0.542 | 0.175/0.155 | 1.0 | 0.0 | - | lead_stopped×1, lead_speed_unsteady×1, lead_off_line×1 | - | 2026-12-11 04:00:25 |
| seed3_s7.5_g2.5_L0.5_E1.8 | 0 | 0 | - | 0.558 | 0.175/0.175 | 1.0 | 0.0 | - | lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| seed4_s0.5_g1.6_L0.5_E1.8 | 0 | 0 | - | 0.56 | 0.181/0.125 | 1.0 | 0.0 | - | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| locnoise_lead_L0.5_E1.8 | 0 | 1 | - | 0.171 | 0.175/0.125 | 1.49 | 0.0 | lane_blocked:predicted_pair_clearance×1, pass_window_missed×1 | lead_off_line×6, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| locnoise_ego_L0.5_E1.8 | 0 | 0 | - | 0.535 | 0.155/0.175 | 1.0 | 0.0 | - | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| locbias_lead_L0.5_E1.8 | 0 | 0 | - | 0.416 | 0.175/0.075 | 1.0 | 56.85 (永久) | - | lead_off_line×3, lead_stopped×2, lead_speed_unsteady×2 | P | 2026-12-11 04:00:25 |
| locbias_ego_L0.5_E1.8 | 0 | 0 | - | 0.505 | 0.087/0.175 | 1.0 | 0.0 | - | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| slowservo_ego_L0.5_E1.8 | 0 | 0 | - | 0.564 | 0.175/0.175 | 1.0 | 0.0 | - | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| slowmotor_ego_L0.5_E1.8 | 0 | 0 | - | 0.559 | 0.181/0.175 | 1.0 | 0.0 | - | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| egofast8_L0.5_E1.8 | 0 | 0 | - | 0.506 | 0.175/0.175 | 1.08 | 0.0 | - | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| egoslow8_L0.5_E1.8 | 0 | 0 | - | 0.611 | 0.175/0.175 | 0.93 | 0.0 | - | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| leadfast10_L0.5_E1.8 | 0 | 0 | - | 0.57 | 0.175/0.125 | 1.0 | 0.0 | - | lead_off_line×3, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| leadslow10_L0.5_E1.8 | 0 | 0 | - | 0.493 | 0.175/0.175 | 1.0 | 0.0 | - | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| leadspeedup_inpass_L0.5_E1.8 | 0 | 0 | - | 0.564 | 0.181/0.175 | 1.0 | 0.0 | - | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| leadslowdown_inpass_L0.5_E1.8 | 0 | 0 | - | 0.564 | 0.181/0.175 | 1.0 | 0.0 | - | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| leadspeedup_t30_L0.5_E1.8 | 0 | 0 | - | 0.535 | 0.175/0.125 | 1.0 | 0.0 | - | lead_off_line×3, lead_stopped×1, lead_speed_unsteady×2 | - | 2026-12-11 04:00:25 |
| radioloss25_L0.5_E1.8 | 0 | 0 | - | 0.56 | 0.175/0.175 | 1.0 | 0.0 | - | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| outage2.5_inpass_L0.5_E1.8 | 0 | 0 | - | 0.564 | 0.181/0.175 | 1.0 | 0.0 | - | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| outage3_alongside_L0.5_E1.8 | 0 | 0 | - | 0.564 | 0.181/0.175 | 1.0 | 0.0 | - | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| leadstop_approach_L0.5_E1.8 | 0 | 0 | - | 0.512 | 0.181/0.175 | 1.0 | 6.25 | - | lead_off_line×2, lead_stopped×2, lead_speed_unsteady×3 | - | 2026-12-11 04:00:25 |
| leadstop_alongside_L0.5_E1.8 | 0 | 0 | - | 0.564 | 0.181/0.175 | 1.0 | 0.0 | - | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| leadstop_perm_inpass_L0.5_E1.8 | 0 | 0 | - | 0.564 | 0.181/0.175 | 1.0 | 0.0 | - | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| leadstuck_alongside_L0.5_E1.8 | 0 | 0 | - | 0.564 | 0.181/0.175 | 1.0 | 0.0 | - | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| seed2_s5_g1.2_L0.6_E1.8 | 0 | 0 | - | 0.535 | 0.175/0.155 | 1.0 | 0.0 | - | lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| seed3_s7.5_g2.5_L0.6_E1.8 | 0 | 0 | - | 0.553 | 0.181/0.125 | 1.0 | 0.0 | - | lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| seed4_s0.5_g1.6_L0.6_E1.8 | 0 | 0 | - | 0.512 | 0.175/0.155 | 1.0 | 0.0 | - | lead_off_line×3, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| locnoise_lead_L0.6_E1.8 | 0 | 0 | - | 0.373 | 0.181/0.125 | 1.0 | 5.55 | - | lead_off_line×5, lead_stopped×2, lead_speed_unsteady×3 | - | 2026-12-11 04:00:25 |
| locnoise_ego_L0.6_E1.8 | 0 | 0 | - | 0.493 | 0.155/0.175 | 1.0 | 0.0 | - | lead_off_line×3, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| locbias_lead_L0.6_E1.8 | 0 | 0 | - | 0.401 | 0.175/0.116 | 1.0 | 61.65 (永久) | - | lead_off_line×3, lead_stopped×2, lead_speed_unsteady×2 | P | 2026-12-11 04:00:25 |
| locbias_ego_L0.6_E1.8 | 0 | 0 | - | 0.479 | 0.087/0.175 | 1.0 | 0.0 | - | lead_off_line×3, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| slowservo_ego_L0.6_E1.8 | 0 | 0 | - | 0.527 | 0.175/0.175 | 1.0 | 0.0 | - | lead_off_line×3, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| slowmotor_ego_L0.6_E1.8 | 0 | 0 | - | 0.531 | 0.175/0.175 | 1.0 | 0.0 | - | lead_off_line×3, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| egofast8_L0.6_E1.8 | 0 | 0 | - | 0.478 | 0.175/0.175 | 1.08 | 0.0 | - | lead_off_line×3, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| egoslow8_L0.6_E1.8 | 0 | 0 | - | 0.584 | 0.175/0.175 | 0.93 | 0.0 | - | lead_off_line×3, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| leadfast10_L0.6_E1.8 | 0 | 0 | - | 0.604 | 0.181/0.125 | 1.0 | 0.0 | - | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| leadslow10_L0.6_E1.8 | 0 | 0 | - | 0.466 | 0.175/0.125 | 1.0 | 0.0 | - | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| leadspeedup_inpass_L0.6_E1.8 | 0 | 0 | - | 0.529 | 0.175/0.175 | 1.0 | 0.0 | - | lead_off_line×3, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| leadslowdown_inpass_L0.6_E1.8 | 0 | 0 | - | 0.529 | 0.175/0.175 | 1.0 | 0.0 | - | lead_off_line×3, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| leadspeedup_t30_L0.6_E1.8 | 0 | 0 | - | 0.319 | 0.175/0.125 | 1.0 | 0.0 | - | lead_off_line×2, lead_stopped×1, lead_speed_unsteady×2 | - | 2026-12-11 04:00:25 |
| radioloss25_L0.6_E1.8 | 0 | 0 | - | 0.53 | 0.175/0.175 | 1.0 | 0.0 | - | lead_off_line×3, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| outage2.5_inpass_L0.6_E1.8 | 0 | 0 | - | 0.529 | 0.175/0.175 | 1.0 | 0.0 | - | lead_off_line×3, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| outage3_alongside_L0.6_E1.8 | 0 | 0 | - | 0.529 | 0.175/0.175 | 1.0 | 0.0 | - | lead_off_line×3, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| leadstop_approach_L0.6_E1.8 | 0 | 0 | - | 0.454 | 0.175/0.175 | 1.0 | 6.3 | - | lead_off_line×2, lead_stopped×2, lead_speed_unsteady×3 | - | 2026-12-11 04:00:25 |
| leadstop_alongside_L0.6_E1.8 | 0 | 0 | - | 0.529 | 0.175/0.175 | 1.0 | 0.0 | - | lead_off_line×3, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| leadstop_perm_inpass_L0.6_E1.8 | 0 | 0 | - | 0.529 | 0.175/0.175 | 1.0 | 0.0 | - | lead_off_line×3, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |
| leadstuck_alongside_L0.6_E1.8 | 0 | 0 | - | 0.529 | 0.175/0.175 | 1.0 | 0.0 | - | lead_off_line×3, lead_stopped×1, lead_speed_unsteady×1 | - | 2026-12-11 04:00:25 |

## 事件

- slowservo_ego_L0.4_E1.4 t=25.55~25.9 ['ego_wall'] min_pair=0.797 ego={'s': 3.49, 'd': 0.366, 'v': 0.82, 'steer': -0.226, 'wall': 0.046} lead={'s': 2.14, 'd': -0.152, 'v': 0.4, 'steer': -0.414, 'wall': 0.691}
- slowservo_ego_L0.4_E1.4 t=71.05~71.5 ['ego_wall'] min_pair=0.748 ego={'s': 3.49, 'd': 0.365, 'v': 0.83, 'steer': -0.217, 'wall': 0.046} lead={'s': 2.17, 'd': -0.132, 'v': 0.4, 'steer': -0.412, 'wall': 0.691}
