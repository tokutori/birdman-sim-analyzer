# birdman-sim-analyzer

人力飛行機（鳥人間コンテストの滑空部門）の飛行をシミュレーションで評価する
ための道具である。物理モデル
[`birdman-sim-physics`](https://github.com/tokutori/birdman-sim-physics)
の挙動を調べ、実測の飛行ログと比較し、自動操縦の制御則（操縦のやり方の
決め方）を試す。

**目的は評価であり、合否判定の関門ではない。** ここで得た知見は物理モデル
や機体・操縦の改善に使う。本リポジトリは物理 crate のみに依存し、ゲーム
本体には依存しない。物理 crate の公開 API で作れないものは、それ自体が
境界の所見として記録する（[docs/physics-boundary.md](docs/physics-boundary.md)）。

## 読む順序

1. 本 README の「代表結論」— 何が分かったか。
2. [docs/pilot-guidance.md](docs/pilot-guidance.md) — パイロット向けの
   操縦指針。体重移動で操縦する人が最初に読む文書である。
3. 詳細 docs（末尾の案内）— 制御則、実機誤差モデル、実測比較の記録。

## 代表結論

部門とは「使えるデータと動かせる操縦装置の制約」である。体重移動のみ
（CG-only）、昇降舵のみ（elevator-only）、併用、無制御を比べた。

- 理想観測（真の状態が遅れなく分かる条件）では部門差は数 m である。
  操舵のみ 373.9 m、体重移動のみ 369.1 m、併用 365.7 m。
- センサ誤差・遅延・突風・機体個体差を入れると、応答の速い昇降舵が
  平均・下位テール（悪い側の結果）ともに最も強い。実機向け autopilot は
  指令スルー制限と指数減衰内側ループで、距離を保ったまま舵移動量を
  167.7 deg から 27.6–37.8 deg へ減らせる。距離重視は
  `elevator-autopilot-slew015`、均衡は `elevator-autopilot-slew010`、
  静穏は `elevator-autopilot-exp06-flare075`、失速余裕重視は
  `elevator-autopilot-exp06-g0110` である。モンテカルロ（誤差を抽選して
  繰り返す評価）60 回（training seed 集合）で平均 307.3–313.7 m、
  p10（下位10%点）170.9–182.2 m であり、検証・試験 seed でも
  順序は保つ（seed 集合間の絶対値差は抽選の偏りであり、比較は
  同一集合内で行う）。
- センサ単独損失の帰属（制御周期・推定器・制御則を固定した
  比較）では高度センサが支配的で −22.6 m、60 ms 遅延が −16.7 m
  である。人間 CG 操縦へ昇降舵ピッチレートダンパ
  （`δe = Kq·q`）を足す評価では、Kq = 0.2 s のみが実機条件で
  有効であり（stage2 248.9 → 277.8 m）、Kq = 0.1 s はサーボ
  バックラッシュの不感帯に埋もれ、high-pass 形式は逆効果
  であった。詳細は docs を参照する。
- 人力の体重移動は、巡航では「小さく遅い移動を早く始める」ことで
  振動を抑えられる。低高度からの急な引き起こし（フレア）は
  バルーニング（浮き上がって失速に近づく現象）を起こしやすく、
  引き切りすぎない手順が有効である。詳細は操縦指針を参照する。
- 「何が何でも250m飛ばす部門」は、距離の最大化ではなく、
  どれだけ過酷・異常な環境でも 250 m に到達できるかを競う。
  異常軸は全32軸（センサ・昇降舵の故障、重心ズレ、乱流・
  下降流、低速発進・追い風発進、初期条件、複合）であり、指標は
  L90 / L50（到達率90% / 50%以上を保つ最大レベル）である。
  現行の均衡型は昇降舵のみの `turb170`（turb124 に
  エネルギー項・姿勢ゲイン・初期方位捕捉を加えたもの）であり、
  故障検知・隔離（FDI。センサ検証、代替推定、逆接続検知、
  全系統喪失時の固定指令）を持つ。2026-12-14 の改善第23段
  （全31軸、10試行/セル）で L90 / L50 合計は training
  108 / 128、validation 112 / 130、test 108 / 125 であり、
  3シード L90 合計 328 は候補中最大である。発進条件軸では
  低速発進 6.0 m/s・機首上げ8°（L90 / L50 = 6/6）と
  追い風1.0 m/s（同 3/3）まで全シードで保つ。弱い軸は
  複合（composite-chaos、L90 = 0）、ウインドシア・突風、
  離散ガスト、機首下げ初期ピッチと機首上げ初期角速度である。
  第24段で追加した操舵逆転＋高ノイズ複合軸では、逆接続単独・
  ノイズ単独は概ね到達するのに対し、ノイズ×10 の複合で
  到達率が 24〜40% へ崩れる。逆接続検知器のノイズ頑健化が
  次の改善対象である。詳細は
  [docs/survival-250.md](docs/survival-250.md) を参照する。
- 実測との距離比較は定義を揃える必要がある。実測 GPS の累積航跡長
  468.85 m と始終点間の変位 428.05 m は 40.80 m 異なる。
  飛行後半の高度維持は強い地面効果ではなく、減速による
  運動エネルギーの変換が主である。沈下率は高度のみでは
  巡航比34%まで下がるが、エネルギー高度
  $H = h + V^2/(2g)$ の減衰率は同71%であり、比較器は
  両者を併記する。実測ピッチは符号の異なる2系統
  （`bno_pitch` と `data_air_bno_pitch`、相関 −0.984）が
  あり、系統を確認せずに使わない。詳細は
  [docs/flight-log-comparison.md](docs/flight-log-comparison.md)
  を参照する。

![各部門最良・理想観測](docs/figures/best-per-division-ideal.svg)

![実機条件の部門別要約](docs/figures/cg-vs-elevator-realworld-summary.svg)

## 代表ベンチマーク

custom exit（対気速度 8.0 m/s、重心高度 11.0 m、ピッチ −5°、
向かい風 2 m/s）での飛距離である。stage2 はセンサ誤差・推定・
60 ms 遅延を含む条件、MC60 は突風と機体・センサ誤差の
モンテカルロ 60 回（training seed 集合）である。失速は MC60 の
失速迎角超過件数、移動量は MC60 平均のエレベータ総移動量である。
2026-12-12 の外部レビュー修正（センサ取付位置、フレア状態機械、
鉛直風推定、迎角推定誤差の記録等）後の数値であり、変更理由と
新旧は docs/realworld-model.md に記録する。算出時点は physics rev
`850f9a16`（crate 0.3.0、`PHYSICS_MODEL_VERSION` 12）である。

| 部門・代表制御則 | 理想 [m] | stage2 [m] | MC60 平均 / p10 [m] | 失速 | 移動量 [deg] |
|---|---:|---:|---:|---:|---:|
| 無制御 hands-off | 294.2 | 294.2 | — | — | 0.3 |
| 体重移動のみ sf-v5 | 369.1 | 278.4 | 245.8 / 129.5 | 2/60 | — |
| 体重移動のみ・人間制約 cg-human-tuned | 296.7 | 248.9 | 239.7 / 115.8 | 5/60 | 0.3 |
| 体重移動（人間）＋ダンパ＋巡航平滑化 tau 0.3 | 245.2 | 287.5 | 252.0 / 130.3 | 2/60 | 6.4 |
| 昇降舵のみ・理想上限 elevator-ideal-tuned | 373.9 | 210.6 | — | — | — |
| 昇降舵のみ・実機 elevator-autopilot-slew015（距離） | — | 347.7 | 313.7 / 182.2 | 4/60 | 56.8 |
| 昇降舵のみ・実機 elevator-autopilot-slew010（均衡） | 348.2 | 347.6 | 311.5 / 174.1 | 3/60 | 37.8 |
| 昇降舵のみ・実機 elevator-autopilot-exp06-flare075（静穏） | 348.6 | 347.3 | 311.1 / 176.2 | 1/60 | 31.3 |
| 昇降舵のみ・実機 elevator-autopilot-exp06-g0110（失速寄り静穏） | 345.1 | 348.5 | 307.3 / 170.9 | 1/60 | 27.6 |
| 併用 combined-separated | 365.7 | 313.2 | 267.1 / 148.3 | 2/60 | 73.6 |

250m部門の均衡型 `turb170` は評価条件と指標が異なるため
上表には入れない。部門標準条件（竜海出口、向かい風
1.0 m/s、stage2）での評価は docs/survival-250.md にある。

チューニング履歴や細かい掃引結果は README に追記せず、
[docs/controllers.md](docs/controllers.md) と
[docs/realworld-model.md](docs/realworld-model.md) に記録する。
README の数値は上表のみとし、更新時は physics rev と
`PHYSICS_MODEL_VERSION` を併記する。

## 構成

- `src/division.rs` — 部門の定義。動かせる操縦装置と得られる
  データのみを定め、制御則の詳細には立ち入らない。
- `src/control/` — 制御則と推定器。物理 crate に依存しない
  純粋 Rust であり、将来の切り出しを想定する。
- `src/sim/` — 実機センサ・サーボ・風場・モンテカルロの実行層。
- `src/aircraft/` — 機体定数と接触形状。
- `src/analysis/` — 実測ログ比較、評価指標、グラフ生成。
- `src/survival.rs` — 「何が何でも250m飛ばす部門」の
  異常軸、故障注入、L90 / L50 評価。`src/control/fdi.rs` は
  故障検知・隔離である。
- `src/factory.rs` — 制御則の組み立て。`src/main.rs` は
  入口のみであり、CLI 解析は `src/cli.rs`、実験の実行は
  `src/experiments.rs` と `src/monte_carlo.rs`、報告と解釈は
  `src/report.rs` と `src/interpretation.rs` に分ける。
- `scripts/` — 実測データ取得。`results/` — 生成した比較結果。
- `tools/plot/` — グラフ生成。共通部品 `common.py` と用途別
  エントリ `compare.py`（距離軸10段パネル標準形）、
  `activity.py`（距離とエレベータ移動量の散布図）、
  `robustness.py`、`survival.py`（250m部門のヒートマップと
  耐性カーブ）からなる。

## クイックスタート

TORICA の実測データは本リポジトリに含めない。TORICA の
リポジトリから外部キャッシュへ取得する。

```sh
scripts/fetch-torica-data.sh            # ~/workspace/torica-logs へ取得
cargo run --release                     # 実測ログ比較
cargo run --release -- --probe          # トリム解と操縦符号の確認
cargo run --release -- --custom-exit --exit-speed 8.0 \
  --exit-altitude 11.0 --exit-pitch-deg -5 --headwind 2
cargo run --release -- --custom-exit --exit-speed 8.0 \
  --exit-altitude 11.0 --exit-pitch-deg -5 --headwind 2 \
  --controller elevator-autopilot --realworld stage2
cargo run --release -- --custom-exit --exit-speed 8.0 \
  --exit-altitude 11.0 --exit-pitch-deg -5 --headwind 2 \
  --controller elevator-autopilot --monte-carlo 60
cargo run --release -- --survival250 --survival-set baseline --out-dir results-survival
cargo run --release -- --survival250 --survival-set improved --out-dir results-survival-improved
python3 tools/plot/survival.py results-survival --output-prefix survival --out-dir .
cargo run --release -- --linearize      # 線形化・安定微係数・固有値
cargo run --release -- --derivative-sensitivity  # 微係数同定感度（フゴイド周期）
cargo test                              # スモーク試験
python3 tools/plot/compare.py --title "題名" --output out.png \
  ラベル=results/sim-auto-trim.csv ラベル2=results/sim-hands-off-trim.csv
python3 tools/plot/activity.py summary.csv --output out.png
```

グラフの標準形は距離軸10段パネル（高度、対気速度、
ピッチレート、抗力内訳、迎角、エネルギー高度、
力学的エネルギー内訳、沈下率、パイロット重心位置、
エレベータ舵角）である。内訳は積み上げではなく重ね描きとし、
実線が合計、破線と点線が内訳である。生成のたびに新しい
出力ファイル名を使う。同名上書きはキャッシュされた旧画像が
表示される原因になる。

250m部門の実行時間の予算は理想5分・上限15分である。
適応配分と早期終了により、18軸時点の
8制御器×18軸・10試行/セルの全行列は実時間10分30秒で
あった。軸はその後32軸へ増えており、全行列の実行時間は
再測定が要る。軸を絞った改善ループ（4軸）は約2分45秒
であり、`--survival-axes` と `--survival-controllers` で
対象を絞る。

CLI は直交する3軸で指定する。

| 軸 | 指定 | 意味 |
|---|---|---|
| 部門 | `--division cg-only\|elevator-only\|combined\|hands-off\|auto` | 動かせる操縦装置の制約 |
| 制御則 | `--controller <名前>` | 操縦のやり方。部門と独立に選べる |
| 観測・実機条件 | `--sensors ideal\|realistic`、`--realworld ideal\|stage1\|stage2\|stage3` | 得られるデータと誤差・遅延・突風 |

## 版管理・再現性

物理 crate は `Cargo.toml` で rev を固定する。ブランチやタグは
追わない。結果を読むときは crate version（公開 API）と
`PHYSICS_MODEL_VERSION`（物理方程式と積分の意味）の両方が必要
である。比較結果には analyzer commit、physics rev、実測入力
ハッシュ、CLI 引数、乱数 seed を記録する。モンテカルロの
seed は `--seed-set training|validation|test` で区分し、
チューニングは training、最終評価は test を使う。失速超過
割合には Wilson 95% 信頼区間を併記する。

`results/metrics.md` は自動生成物である。再生成は
`cargo run --release -- --hands-off --cg-only` の後に実測ログ
比較の `--log-file` 実行で行う。手編集は禁止する。

## 詳細ドキュメント

- [docs/pilot-guidance.md](docs/pilot-guidance.md) — 人力 CG 操縦
  指針と数値根拠。パイロットとチームへの共有用である。
- [docs/controllers.md](docs/controllers.md) — 制御則の設計詳細と
  改訂履歴（sf-v1〜v5、棄却案、autopilot の調整根拠）。
- [docs/realworld-model.md](docs/realworld-model.md) — stage1〜3 の
  制約モデル、センサ・推定器、モンテカルロ誤差と感度解析。
- [docs/derivative-sensitivity.md](docs/derivative-sensitivity.md) —
  安定微係数の同定感度。実測フゴイド周期との差を微係数誤差で
  説明できるかの判定。
- [docs/flight-log-comparison.md](docs/flight-log-comparison.md) —
  TORICA 実測ログ比較、距離3定義、過渡応答とフゴイド
  （速度と高度が周期的に入れ替わる振動）の切り分け。
- [docs/physics-boundary.md](docs/physics-boundary.md) — 物理 crate
  公開 API で可能だったことと不足していたこと。
- [docs/survival-250.md](docs/survival-250.md) — 「何が何でも
  250m飛ばす部門」の定義、故障軸、L90 / L50 評価、FDI と
  FHA/FMEA 網羅性点検。
- [docs/standards.md](docs/standards.md) — 航空規格・評価手法の適用
  （飛行性基準、Dryden 乱流、1-cosine 離散ガスト、借用範囲）。
