# 人力 CG 操縦指針

体重移動（CG 移動）でピッチと速度を操縦するパイロット向けの指針である。
反応遅れ 0.30 s、判断更新 0.25 s、高度知覚の刻み 0.25 m を入れた
人間モデルでの検証に基づく。数値根拠の詳細は後段の記録を参照する。

- 巡航: 小さく遅い移動を早く始める。移動速度 0.05 m/s 級が目安であり、
  倍速にするとパイロット誘起振動（PIO、操縦が振動を増幅する現象）で
  約 23 m を失う。知覚した高度・速度の刻みに逐一追従せず、移動指令を
  約 0.3 s の時定数で均すつもりで小さく遅く動く。高度 3 m を切ったら
  平滑化をやめ、フレア引き起こしは遅らせない。全高度で均すとフレアが
  遅れて約 5 m を失う。
- 振動抑制は昇降舵ダンパに任せ、人間は低周波の滑らかな移動のみを行う。
  巡航限定平滑化（tau 0.3、解放高度 3.0 m）と修正ダンパ
  （スルー 2 deg/s）の分担では、MC 平均は同等（252.0 m）のまま
  舵移動量と高周波成分が下がり、失速超過は 2/60 である。
- フレア（着水直前の引き起こし）: 失速まで引き切らない。高度 2 m 付近
  から約 8 s かけて緩やかに引き、目標速度 7.9 m/s 級・迎角 6.9° 級で
  止める手順が 345.4 m であり、失速しない。引き切りすぎると深失速する。
- 理想制御 369.1 m との残差約 24 m は、反応遅れと移動速度による
  人間限界である。

### Human pilot guidance (CG-only, from cg-human-tuned)

Yardsticks at the custom exit, ideal observation: sf-v5
(ideal law, no human limits) 369.1 m, contact 7.45 m/s at
alpha 8.40 deg; cg-human (sf-v5 through the pilot model
unchanged) 276.2 m; cg-human-tuned 297.2 m. Guidance that
survives the 0.30 s reaction delay, 0.25 s decision refresh
and 0.25 m altitude perception step:

- Cruise: small, slow shifts, started early. The tuned
  form moves at 0.05 m/s with gains scaled to 0.4 and a
  0.01 m deadband; doubling the shift rate to 0.10 m/s
  loses about 23 m (274.6 m) to pilot-induced oscillation,
  and full gains lose about 5 m (292.1 m). Do not chase
  each perceived altitude step.
- Flare: do not pull to the stall. The altitude-based
  flare from 2.0 m balloons under human perception and
  contact happens fast (9.11 m/s, alpha 3.19 deg,
  297.2 m). A slow time-based pull that stops at a floor
  equivalent to 1.45 m — target speed held near 7.9 m/s,
  alpha about 6.9 deg, about 1.7 deg short of the stall
  break — reaches 345.4 m with no stall. Pulling through
  to the 1.32 m contact floor deep-stalls (alpha 13.6 deg).
  The reproducible procedure is a gradual pull over
  roughly 8 s from about 2 m, stopping well short of the
  stall, accepting the higher contact speed.
- The remaining gap to sf-v5 (about 24 m from the
  floor-stopped form) is the human limit itself: reaction
  delay and shift rate, not procedure.
