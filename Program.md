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
int direction, beforedirection;	// = analogr - analogl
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

```
unsigned char subsensbuf, marker, sidedeltacount, markerstate, rightmarkercount;	// 0 ~ 255(2^8-1)
unsigned short int encl, encr, encl_row, encr_row, dencl, dencr;	// 0 ~ 65535(2^16-1)
int lengthl, lengthr, prelengthl, prelengthr, velocityl, velocityr;
unsigned int LENGTHPERPULSE;	// (um / pulse)
```
上から、サイドセンサの処理に使う変数、エンコーダの処理に使う変数、エンコーダの処理から計算する処理に使う変数、エンコーダの処理から計算する処理に使う定数。
実際の処理内容については各プログラムを参照のこと。

```
#if D_PWM
#define PWM_STEP_AMPLITUDE 3360		// (288 + 1024 * 3) // PWM Pulse Amplitude
#define PWM_STEP_OMEGA 1000	// PWM Step Omega (unit mrad / s)
uint32_t pwmstepoutput;	// PWM Duty
uint32_t pwmsteptime;	// PWM Step Time
char pwmstepud;	// PWM Step upword or downword
#endif

#if D_ENCODER
uint16_t d_encoder_left, dd_encoder_left, pre_d_encoder_left, d_encoder_right, dd_encoder_right, pre_d_encoder_right;
uint16_t enc1, enc2, enc3;
#endif
```
PWM 出力のデバッグをする際に使用する定数と変数の宣言と、エンコーダのデバッグをする際に使用する定数と変数の宣言。
デバッグをするときだけ使用するため、デバッグをしないときにはいらないのでプリプロセッサで隔離する。

```
// motor
uint16_t commonspeed;

int leftmotor;
int rightmotor;

// switch
uint8_t rotary_value;
char enter;

// flag
uint8_t motorenable;
```
変数宣言。それぞれ、モータのデフォルト値、出力値、ロータリスイッチの読み取り値、スイッチの状態、モータの有効・無効を格納する。

```
/*
プログラム上の方で
#ifdef __GNUC__
#define PUTCHAR_PROTOTYPE int __io_putchar(int ch)
#else
#define PUTCHAR_PROTOTYPE int fputc(int ch, FILE *f)
#endif
が定義されている。
*/

PUTCHAR_PROTOTYPE
{
	HAL_UART_Transmit(&huart6, (uint8_t*) &ch, 1, 0xFFFF);
	return ch;
}
```
__GNUC__ が定義されている状態であれば、PUTCHAR_PROTOTYPE を __io_putchar(int ch) として定義する。
その中身の処理として ```HAL_UART_Transmit...``` となっている。
これで printf 関数が使用可能になる。

```
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* AdcHandle)
{
	// ADC END Program
}
```
アナログセンサの電圧値をデジタルにコンバートした後に呼び出される関数。
ここにアナログ値をバッファしてソートするプログラムを仕掛けた方がタイマーを圧迫しないかもしれない。

```
void led_rgb(char r, char g, char b);
```
led を点灯する関数。今のところ赤しか光らないんだが...？
もっと改良が必要だと思う。

```
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) { ... }
```
タイマーが呼ばれたときの関数。この中で「どのタイマーが呼ばれたのか」で条件分岐してタイマー毎の処理内容を定義する。

タイマー内の処理内容については別記事を用いて記述する。
長ったらしいのでタイマーひとつに対してひとつの記事を書くくらいの気持ちで行う。

```
int main(void) { ... }
```
ようやくメイン処理。

```
	enter = 0;
	motorenable = 0;
	subsensbuf = 0;
	marker = 0;
	sidedeltacount = 0;
	markerstate = 0;
	rightmarkercount = 0;
	leftmotor = 0;
	rightmotor = 0;
	sensgettime = 0;
	prelengthl = 0;
	prelengthr = 0;
	rotary_value = 0;
	beforedirection = 0;
	LENGTHPERPULSE = PI * TIREDIAMETER * PINIONGEAR / SPURGEAR / PULSEPERROTATE;
	commonspeed = COMMONSPEED;
#if D_PWM
	pwmsteptime = 0;
	pwmstepud = 1;
#endif

	for(unsigned char i = 0; CALIBRATIONSIZE > i; i++)
	{
	  analogmax[i] = 0;
	  analogmin[i] = 4096;
	}
```
変数の初期化。どういうことか、CubeIDE では変数宣言と同時に変数の代入ができないために、main が始まった直後に初期化をずらずらと記述する。
main 内のため処理速度についてはそこまで考慮する必要がない。

```
	printf(ESC_DEF);
	printf("\r\n\r\n\r\nStarting Program...\r\n\r\n");


	printf("Push Switch ...\r\n");
	led_rgb(1, 0, 0);	// Red
	while(HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_14))
	{
	  HAL_Delay(100);
	}
```
プログラム開始を知らせる printf スイッチを押すことでプログラムを進める。

```
	printf("Starting Analog Read\r\n");
	if(HAL_ADC_Init(&hadc1) != HAL_OK) { Error_Handler(); }
//  if(HAL_ADCE1_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK) { Error_Handler(); }	// never
//	if(HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) { Error_Handler(); }

	printf("Starting Analog DMA\r\n");
	if(HAL_ADC_Start_DMA(&hadc1, (uint32_t *) analograw, ADC_CONVERTED_DATA_BUFFER_SIZE) != HAL_OK) { Error_Handler(); }

	printf("Starting TIM4 as PWM Generation\r\n");
	HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);	// 50kHz (0.02ms)
	HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_2);
	printf("Starting TIM6\r\n");
	HAL_TIM_Base_Start_IT(&htim6);	// 1ms // PID
#if !DISABLEANOTHERTIMERS
	printf("Starting TIM7\r\n");
	HAL_TIM_Base_Start_IT(&htim7);	// 0.1ms	// SensorGet
#if !TIMERINTEGRATED
	printf("Starting TIM10\r\n");
	HAL_TIM_Base_Start_IT(&htim10);	// 1ms	// D_Sidesensor
	printf("Starting TIM11\r\n");
	HAL_TIM_Base_Start_IT(&htim11);	// 1ms	// sensor sort
#endif
#endif

#if D_ENCODER
	printf("LENGTHPERPULSE = %lu\r\n", LENGTHPERPULSE);
#endif
```
それぞれ、アナログ取得の開始、DMA の開始、タイマーの開始、エンコーダのデバッグが有効な場合は比例定数の表示をする。

```
	printf("Push SW2 to Calibration...\r\n");
	led_rgb(1, 1, 0);	// Yellow
	while(HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_15))
	{
		HAL_Delay(100);
	}
	printf("Push SW1 to End Calibrating...\r\n");
	// https://github.com/YazawaKenichi/Murakumo/blob/main/circuit/cube_v2/README.md
	printf(ESC_MAG);
	while(HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_14))
	{
		for(unsigned char j = 0; CALIBRATIONSIZE > j; j++)
		{
			uint16_t analogbuf = analog[j];
			analogmax[j] = (analogmax[j] < analogbuf) ? analogbuf : analogmax[j];
			analogmin[j] = (analogmin[j] > analogbuf) ? analogbuf : analogmin[j];
#if D_ANALOG
...
#endif
		}
		printf("\r\n");
	}

#if D_ANALOG
...
#endif
	printf(ESC_DEF);
```
アナログセンサのキャリブレーションをする。
ロータリスイッチによってキャリブレーションをするモードを搭載する予定があるので場所は移動するかも...
関数化するといちいち関数を呼び出す処理が入ってしまうので、複数回呼び出す必要が無いようにプログラムを組みたい。
その際にキャリブレーションを一度でもしていないとアナログ値を使った処理をしないようにフラグをさす。

### コース形状の把握
#### エンコーダを用いて把握する
##### 数式の決定
左右のエンコーダの値から旋回半径とその時間を計算する。

以下の式の場合、旋回半径が正の時右回り、旋回半径が負の時左回りとなるが、旋回半径は正の値しかとらないので、(左長さ) と (右長さ) の大小で条件分岐が必要。

(旋回半径) = (トレッド) / 2 * ((左長さ) + (右長さ)) / ((左長さ) - (右長さ))

旋回半径から速度の目標値を出す。

R10 cm 含めて走行できる最速は 750 mm / s であることが分かっている。

(その型の最大値) は、理想的には無限大 inf として表したいところであるが、その値は現実的に扱えない大きさなので、旋回半径を格納する型の最大値を無限大として扱うようにしている。

(目標速度) = (一走目の目標速度) + ((二走目の目標速度) - (一走目の目標速度)) * ((旋回半径) - (最小旋回半径)) / ((その型の最大値) - (最小旋回半径))

##### それぞれの変数がどこでどのように代入されていくのかを考える
(最小旋回半径) (二走目の目標速度)






