# LEO constellation handover (src/ntn_engine/leo, scripts/eval_leo.py)

Walker-delta 720/24/1, 600 km, 53 deg, mask 25 deg, S-band 2 GHz, 60 min, dt 5 s (see docs/results_leo.txt).
| lat | policy | HO/h | mean el | |Doppler| max | mean TA step at HO | K_offset |
|---|---|---|---|---|---|---|
| 13 | max_elev (greedy, 5 deg hyst) | 22 | 54 deg | 36 kHz | 0.68 ms | 9 |
| 13 | longest_visible | 17 | 45 deg | 40 kHz | 2.6 ms | 9 |
| 45 | max_elev | 44 | 65 deg | 30 kHz | 0.34 ms | 9 |
| 45 | longest_visible | 14 | 45 deg | 40 kHz | 1.4 ms | 9 |
Visibility-aware selection cuts handovers by 23-68% but serves at lower elevation (more path loss in a real link budget, not modelled here)
and produces larger TA/Doppler jumps at each handover (ms-level, tens of kHz): the new satellite's SIB19 timing must be applied atomically.
`balanced` (smallest TA step among near-best candidates) helped only at 45 deg. Not modelled: link budget, beam handover inside a satellite,
inter-satellite links, feeder-link switching, gateway visibility.
