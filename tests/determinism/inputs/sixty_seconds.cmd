# Viper determinism input v2: 60 s of sim time at 400 Hz in the M2 testbed
# world (1,000 dummy aircraft). Generated once by hand-written rules; edit
# freely, then re-record goldens.
seed 20261215
ticks 24000
hash_every 1000
entities 1000
# tick command value_in_thousandths  |  tick tune <tunable> value_in_thousandths
0 throttle 800
400 throttle 1000
2000 pitch 150
3200 pitch 0
4000 roll -600
4333 pitch 100
4901 throttle 650
5700 roll 450
6033 pitch -137
6601 throttle 1000
7400 roll -300
7733 pitch 174
8000 tune testbed.climb_gain 35
8301 throttle 420
9100 roll 900
9433 pitch -211
10001 throttle 880
10800 roll -1000
11133 pitch 248
11701 throttle 1000
12500 roll 250
12833 pitch -285
13401 throttle 650
14200 roll 0
14533 pitch 322
15101 throttle 1000
15900 roll 700
16000 tune testbed.jink_per_mille 120000
16233 pitch -359
16801 throttle 420
17600 roll -450
17933 pitch 396
18501 throttle 880
19300 roll 300
19633 pitch -433
20201 throttle 1000
21000 tune testbed.player_thrust 60000
21000 throttle 300
21001 roll 0
21001 pitch -80
