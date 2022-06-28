2022/06/27 時点

# Overview
プログラムの開始。
初期化など。
タイマーがすべて起動するが、動作はしないように if 文を用いて読み飛ばす。
ボタンを押してセンサのキャリブレーションをする。
ボタンを押して走行を開始する。
リセットボタンが押されるまで動作を続ける。

# Detail
```
#ifdef __GNUC__
#define PUTCHAR_PROTOTYPE int __io_putchar(int ch)
#else
#define PUTCHAR_PROTOTYPE int fputc(int ch, FILE *f)
#endif
```
printf 関数を使用できるようにするマクロ。

```
#define PLAY 1
#define D_ANALOG 0
#define D_MOTOR 0
...
```
プリプロセッサを用いてコンパイルするプログラムを選択する。
プリプロセッサの詳細は『プリプロセッサ C 言語』とかでググれば出る。

```
#define PI 3
#define TIREDIAMETER 21000
#define PULSEPERROTATE 1024
...
```
エンコーダで読み取ったパルス数から長さに換算するときに使用する定数。
現在 FPU を無効化しているため、すべての数値を整数で扱う必要がある。
そのために円周率 PI は 3 として扱っている。
TIREDIAMETER はタイヤの直径であるが、単位をマイクロメートルとして扱うことで、計算結果の整数部分を増やす狙いがある。
詳しいことは後述するが、ここの単位が進んだ距離の長さの単位と一致する。

```
#define ADC_CONVERTED_DATA_BUFFER_SIZE 16	// ADC Channel Count
#define SENSGETCOUNT 9
```
ADC_CONVERTED_DATA_BUFFER_SIZE
ADC を全部で合計で何個使うのかという値。
実際にすべて使うかどうかは別として ADC を有効にしている数を入れる。
SENSGETCOUNT
ADC を何回取得したら中央値を取るのかという値。
ノイズ対策として、センサを SENSGETCOUNT 回取得したら、ソートして中央値を取るようなプログラムを組んでいる。

```
#define COMMONSPEED 700
#define KPL 30
#define KPR 30
...
```
PID 制御のデフォルト値とゲイン値。
詳細は PID 制御でググれカス。

```
#if D_PWM
#define STATICPWM 1
#endif

#define ESC_MAG	"\x1b[35m"
#define ESC_RED "\x1b[31m"
#define ESC_YEL	"\x1b[33m"
#define ESC_GRE	"\x1b[32m"
#define ESC_CYA	"\x1b[36m"
#define ESC_BLU	"\x1b[34m"
#define ESC_DEF "\x1b[39m"
```
デバッグ用の定義宣言。
STATICPWM を 1 にすると、一定の PWM 出力をする。
モータを一定速度で回したいときに使用する。
"\x1b[***" は C 言語のエスケープシーケンス。
記述しているものはすべて文字色を変更するものだが、ほかにもカーソルを移動したり、画面を初期化することができるシーケンスもある。
詳しくは『C 言語 エスケープシーケンス』でググれ。

```
uint16_t analograw[ADC_CONVERTED_DATA_BUFFER_SIZE];
```
生のアナログデータを格納する。

```
#if ATTACH_LONGSENSOR	// use normal sensor and long sensor
#define CALIBRATIONSIZE 16
#else
#if USE_LONGSENSOR	// only use long sensor
#define CALIBRATIONSIZE 4
#else
#define CALIBRATIONSIZE 12
#endif
#endif
```
プリプロセッサを用いてセンサを何個使うか選択できるようにする。
パターンとしては三つで、先読みセンサとメインセンサ両方を使う場合と、どちらか一方のみを使う場合。

```
uint16_t analog[CALIBRATIONSIZE] = {0};
uint16_t analogmax[CALIBRATIONSIZE];
uint16_t analogmin[CALIBRATIONSIZE];
uint16_t analogbuffers[SENSGETCOUNT][CALIBRATIONSIZE];

uint16_t analograte[CALIBRATIONSIZE] = {0};
uint16_t analogr, analogl;	// Sum Right Analog Sensor, Sum Left Analog Sensor
int direction, beforedirection = 0;	// = analogr - analogl
unsigned char sensgettime;
uint8_t calibrationsize;
```
analog にはソートして中央値を取られた後のセンサ値を格納する。
この配列にはノイズが乗っていない。
analogmax, analogmin, analogbuffers は意味が予想できるであろう、最大値、最小値、一時的値の格納に使用する。
センサ一つにつきひとつづつ必要なので配列の要素数は実際に使用するセンサの数と同じにする。
analogbuffers には SENSGETCOUNT 回分のアナログ値が入る。
analograte は、最大値と最小値を取った後、実際に走行させるときに、今現在のアナログ値がどのくらいの割合の位置にいるのかを格納する配列。
最大値で 1000 で、最小値で 0 となるように計算して格納する。
analogr, analogl はセンサを右と左に分割してそれぞれの analograte の総和を格納する。
direction はラインの角度を示す。単位は analogr と analogl と同じ単位。
この direction に対して比例定数をかけることで P 制御が可能になる。
analogl を目標値とし、analogr を現在地として PID 制御するような形でプログラムすることが可能になる。
sensgettime はセンサの取得回数を入力していく変数。
0 ~ SENSGETCOUNT の間。









