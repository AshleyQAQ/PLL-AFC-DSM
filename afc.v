
`timescale 1ns / 1ps

module afc(PLL_AFC_EN_first,AFC_START,PLL_FREF,VCMP,PLL_PLLREADY,PLL_ERROR_AFC,PLL_AFC_FBEXP,
AFC_RESETB,State,Fbw,DIV,MASH,finish,point,ref_freq,ref_error,manual,DIV_manual,MASH_manual,Fbw_manual);

parameter DELAY_NUM=1000;//等待计数周期的数目，40M参考频率对应25u等待时间

input  PLL_AFC_EN_first, AFC_START;  
input  PLL_FREF;         
input [1:0] VCMP;     
input AFC_RESETB;
input [5:0]point;  //afc完成之后通过输入频点可以直接输出对应的分频比和频带控制字     
input [1:0]ref_freq;
input wire [7:0]DIV_manual;//manual后缀为手动输入，在手动模式和参考频率不在规划范围内时使用
input wire [19:0]MASH_manual;
input wire [7:0]Fbw_manual;

output PLL_PLLREADY;
output PLL_ERROR_AFC;
output [1:0]PLL_AFC_FBEXP;
output [7:0]State;
output [7:0]Fbw;
output [7:0]DIV;
output [19:0]MASH;
output finish;
output ref_error;
output manual;


wire [5:0]point;
wire  AFC_START; 
wire  PLL_FREF ;           
wire [1:0] VCMP;              
wire AFC_RESETB;
wire PLL_PLLREADY;
wire PLL_ERROR_AFC;
wire [1:0]PLL_AFC_FBEXP;//表示频带是否向上或向下覆盖全
wire [7:0]State;
wire [7:0]Fbw;
wire finish;
wire [1:0]ref_freq;//参考频率模式，00表示76.8M，01表示38.4M，10表示52M
wire ref_error;//表示参考频率不在规划范围内
wire PLL_AFC_EN_first;



reg PLL_ERROR_AFC_reg;
wire PLL_ERROR_AFC_reg_pre;
reg [1:0]PLL_AFC_FBEXP_reg;
wire [1:0]PLL_AFC_FBEXP_reg_pre;
//wire [1:0]PLL_AFC_FBEXP_state06;
wire [1:0]PLL_AFC_FBEXP_state07;
wire [1:0]PLL_AFC_FBEXP_state08;
//reg [7:0]DIV_INT_reg;
//reg [19:0]DIV_FRA_reg;
reg [7:0] AFC_State_cs;
reg [11:0] Count_reg;//用于等待环路稳定的计数信号
wire [11:0] Count_reg_pre;//用于等待环路稳定的计数信号
wire	[11:0]	Count_state05;
reg PLL_PLLREADY_reg;
wire PLL_PLLREADY_reg_pre;
reg [5:0] cycle_count_reg;
wire [5:0] cycle_count_reg_pre;
reg [7:0]Fmin_reg,Fmax_reg;
wire [7:0]Fmin_reg_pre,Fmax_reg_pre;
reg [7:0]Fbw_reg;
wire [7:0]Fbw_reg_state04;
wire [7:0]Fbw_reg_pre;
reg [19:0]fpoint_fradiv_reg[32:0];
reg [7:0]fpoint_intdiv_reg[32:0];
reg [7:0]point_fbw_reg[32:0];//用于存储33个频点对应的频带控制字，为33*8比特的存储器
wire [7:0]point_fbw_reg_pre[32:0];//用于存储33个频点对应的频带控制字，为33*8比特的存储器
reg finish_reg;
wire finish_reg_pre;
reg ref_error_reg;//表示参考频率不在规划范围内
wire ref_error_reg_pre;//表示参考频率不在规划范围内
reg manual_reg;
wire manual_reg_pre;
//reg [7:0]DIV_reg;

//AFC_State Process
wire	[7:0]	AFC_State_cs_pre;
reg	[7:0]	AFC_State_ns;	//in case

always@(posedge PLL_FREF or negedge AFC_RESETB)
if(!AFC_RESETB)
	AFC_State_cs	<=	8'h00;
else
	AFC_State_cs	<=	AFC_State_cs_pre;
assign	AFC_State_cs_pre	=	(ref_freq==2'b11)      ?       8'h0c   :
					AFC_State_ns;

always@(AFC_State_cs or PLL_AFC_EN_first or AFC_START or Count_reg or VCMP or Fbw_reg or cycle_count_reg)
case(AFC_State_cs)
	8'h00	:	AFC_State_ns	<=	(!PLL_AFC_EN_first)	?	8'h0c	:	8'h01;
	8'h01	:	AFC_State_ns	<=	(!AFC_START)		?	8'h02	:	8'h01;
	8'h02	:	AFC_State_ns	<=	(AFC_START)		?	8'h03	:	8'h02;
	8'h03	:	AFC_State_ns	<=	8'h04;
	8'h04	:	AFC_State_ns	<=	8'h05;
	8'h05	:	AFC_State_ns	<=	(Count_reg==DELAY_NUM)	?	8'h06	:	8'h05;
	8'h06	:	AFC_State_ns	<=	(VCMP==2'b10)		?	8'h07	:
						(VCMP==2'b01)		?	8'h08	:
						(VCMP==2'b00)		?	8'h09	:	8'h0a;
	8'h07	:	AFC_State_ns	<=	(Fbw_reg>8'h01)		?	8'h04	:	AFC_State_cs;
	8'h08	:	AFC_State_ns	<=	(Fbw_reg!=8'd127)	?	8'h04	:	AFC_State_cs;
	8'h09	:	AFC_State_ns	<=	AFC_State_cs;
	8'h0a	:	AFC_State_ns	<=	8'h0b;
	8'h0b	:	AFC_State_ns	<=	(cycle_count_reg==6'd32)	?	8'h0b	:	8'h03;
	8'h0c	:	AFC_State_ns	<=	8'h0c;
	default	:	AFC_State_ns	<=	AFC_State_cs;
endcase

//Register Process
always@(posedge PLL_FREF or negedge AFC_RESETB)
if(!AFC_RESETB)
begin
	PLL_ERROR_AFC_reg	<=	1'b0;
	PLL_AFC_FBEXP_reg	<=	2'b00;
	Count_reg		<=	12'h000;
	PLL_PLLREADY_reg	<=	1'b0;
	cycle_count_reg		<=	6'h00;
	Fbw_reg			<=	8'h40;
	finish_reg		<=	1'b0;
	ref_error_reg		<=	1'b0;
	manual_reg		<=	1'b0;
	Fmin_reg		<=	8'h00;
	Fmax_reg		<=	8'h00;
end
else
begin
	PLL_ERROR_AFC_reg	<=	PLL_ERROR_AFC_reg_pre;
	PLL_AFC_FBEXP_reg	<=	PLL_AFC_FBEXP_reg_pre;
	Count_reg		<=	Count_reg_pre;
	PLL_PLLREADY_reg	<=	PLL_PLLREADY_reg_pre;
	cycle_count_reg		<=	cycle_count_reg_pre;
	Fbw_reg			<=	Fbw_reg_pre;
	finish_reg		<=	finish_reg_pre;
	ref_error_reg		<=	ref_error_reg_pre;
	manual_reg		<=	manual_reg_pre;
	Fmin_reg		<=	Fmin_reg_pre;
	Fmax_reg		<=	Fmax_reg_pre;
end

assign	PLL_ERROR_AFC_reg_pre	=	(AFC_State_cs==8'h09)	?	1'b1	:	1'b0;
assign	PLL_AFC_FBEXP_reg_pre	=	
					(AFC_State_cs==8'h07)	?	PLL_AFC_FBEXP_state07	:
					(AFC_State_cs==8'h08)	?	PLL_AFC_FBEXP_state08	:
					2'b00;

assign	PLL_AFC_FBEXP_state07	=	!(Fbw_reg>8'h01)	?	2'b01	:	2'b00;
assign	PLL_AFC_FBEXP_state08	=	(Fbw_reg==8'd127)	?	2'b10	:	2'b00;
assign	Count_reg_pre		=	(AFC_State_cs==8'h00)	?	12'h000		:
					(AFC_State_cs==8'h05)	?	Count_state05	:
					Count_reg;
assign	Count_state05		=	(Count_reg==DELAY_NUM)	?	12'h000	:	Count_reg+12'h001;
assign	PLL_PLLREADY_reg_pre	=	(AFC_State_cs==8'h03)	?	1'b0	:
					(AFC_State_cs==8'h0b)	?	1'b1	:	
					1'b0;
assign	cycle_count_reg_pre	=	(AFC_State_cs==8'h0b)	?	((cycle_count_reg!=6'd32)	?	(cycle_count_reg+6'd01)	:	cycle_count_reg)	:	
					cycle_count_reg;
assign	Fbw_reg_pre		=	(AFC_State_cs==8'h04)	?	Fbw_reg_state04	:	Fbw_reg;
assign	Fbw_reg_state04		=	((Fmin_reg+Fmax_reg)/2);
assign	finish_reg_pre		=	(AFC_State_cs==8'h0b)	?	((cycle_count_reg==6'd32)	?	1'b1	:	finish_reg)	:
					finish_reg;
assign	ref_error_reg_pre	=	(ref_freq==2'b11)	?	1'b1	: 1'b0;
					
assign	manual_reg_pre		=	(AFC_State_cs==8'h0c)	?	1'b1	:	1'b0;
assign	Fmax_reg_pre		=	(AFC_State_cs==8'h03)	?	8'h80	:
					(AFC_State_cs==8'h07)   ?       ((Fbw_reg>8'h01)	?	Fbw_reg	:	Fmax_reg)	:
					(AFC_State_cs==8'h08)   ?       ((Fbw_reg!=8'd127)	?	Fmax_reg	:	Fmax_reg)	:
					Fmax_reg;
assign	Fmin_reg_pre		=	(AFC_State_cs==8'h03)	?	8'h00	:
					(AFC_State_cs==8'h07)   ?       ((Fbw_reg>8'h01)	?	Fmin_reg	:	Fmin_reg)	:
					(AFC_State_cs==8'h08)   ?       ((Fbw_reg!=8'd127)	?	Fbw_reg	:	Fmin_reg)	:
					Fmin_reg;

genvar i;
generate
for(i=0;i<33;i=i+1)
begin: gen_point_fbw_reg

always@(posedge PLL_FREF or negedge AFC_RESETB)
if(!AFC_RESETB)
	point_fbw_reg[i]	<=	8'h00;
else
	point_fbw_reg[i]	<=	point_fbw_reg_pre[i];

assign	point_fbw_reg_pre[i]	=	(AFC_State_cs==8'h0b)	?	((cycle_count_reg==i)	?	Fbw_reg	:	point_fbw_reg[i]	)	:
					point_fbw_reg[i];
end
endgenerate

always@(ref_freq) 
begin
case(ref_freq)
2'b00://76.8M
begin
{fpoint_intdiv_reg[0],fpoint_fradiv_reg[0]}<=28'b01100100_1000_0000_0000_0000_0000   ;//频点0:2412M,100.5
{fpoint_intdiv_reg[1],fpoint_fradiv_reg[1]}<=28'b01100100_1011_0101_0101_0101_0100   ;//频点1:2417M,100.708333
{fpoint_intdiv_reg[2],fpoint_fradiv_reg[2]}<=28'b01100100_1110_1010_1010_1010_1001   ;//频点2:2422M,100.916666
{fpoint_intdiv_reg[3],fpoint_fradiv_reg[3]}<=28'b01100101_0010_0000_0000_0000_0000   ;//频点3:2427M,101.125
{fpoint_intdiv_reg[4],fpoint_fradiv_reg[4]}<=28'b01100101_0101_0101_0101_0101_0101   ;//频点4:2432M,101.3333
{fpoint_intdiv_reg[5],fpoint_fradiv_reg[5]}<=28'b01100101_1000_1010_1010_1010_1001   ;//频点5:2437M,101.541666
{fpoint_intdiv_reg[6],fpoint_fradiv_reg[6]}<=28'b01100101_1100_0000_0000_0000_0000   ;//频点6:2442M,101.75
{fpoint_intdiv_reg[7],fpoint_fradiv_reg[7]}<=28'b01100101_1111_0101_0101_0101_0100   ;//频点7:2447M,101.958333
{fpoint_intdiv_reg[8],fpoint_fradiv_reg[8]}<=28'b01100110_0010_1010_1010_1010_0011   ;//频点8:2452M,102.16666
{fpoint_intdiv_reg[9],fpoint_fradiv_reg[9]}<=28'b01100110_0110_0000_0000_0000_0000   ;//频点9:2457M,102.375
{fpoint_intdiv_reg[10],fpoint_fradiv_reg[10]}<=28'b01100110_1001_0101_0101_0101_0001   ;//频点10:2462M,102.58333
{fpoint_intdiv_reg[11],fpoint_fradiv_reg[11]}<=28'b01100110_1100_1010_1010_1010_1001   ;//频点11:2467M,102.791666
{fpoint_intdiv_reg[12],fpoint_fradiv_reg[12]}<=28'b01100111_0000_0000_0000_0000_0000   ;//频点12:2472M,103
{fpoint_intdiv_reg[13],fpoint_fradiv_reg[13]}<=28'b01100111_1000_0000_0000_0000_0000   ;//频点13:2484M,103.5
{fpoint_intdiv_reg[14],fpoint_fradiv_reg[14]}<=28'h59_ee38e   ;//频点14:5180M,89.930555
{fpoint_intdiv_reg[15],fpoint_fradiv_reg[15]}<=28'h5a_1aaaa   ;//频点15:5190M,90.104166
{fpoint_intdiv_reg[16],fpoint_fradiv_reg[16]}<=28'h5a_471c7   ;//频点16:5200M,90.277777
{fpoint_intdiv_reg[17],fpoint_fradiv_reg[17]}<=28'h5a_a0000       ;//频点17:5220M,90.625
{fpoint_intdiv_reg[18],fpoint_fradiv_reg[18]}<=28'h5a_cc71c   ;//频点18:5230M,90.798611
{fpoint_intdiv_reg[19],fpoint_fradiv_reg[19]}<=28'h5a_f8e38   ;//频点19:5240M,90.972222
{fpoint_intdiv_reg[20],fpoint_fradiv_reg[20]}<=28'h5b_51c71   ;//频点20:5260M,91.319444
{fpoint_intdiv_reg[21],fpoint_fradiv_reg[21]}<=28'h5b_7e38e   ;//频点21:5270M,91.493055
{fpoint_intdiv_reg[22],fpoint_fradiv_reg[22]}<=28'h5b_aaaaa   ;//频点22:5280M,91.666666
{fpoint_intdiv_reg[23],fpoint_fradiv_reg[23]}<=28'h5c_038e3   ;//频点23:5300M,92.013888
{fpoint_intdiv_reg[24],fpoint_fradiv_reg[24]}<=28'h5c_30000       ;//频点24:5310M,92.1875
{fpoint_intdiv_reg[25],fpoint_fradiv_reg[25]}<=28'h5c_5c71c   ;//频点25:5320M,92.361111
{fpoint_intdiv_reg[26],fpoint_fradiv_reg[26]}<=28'h5f_0d555   ;//频点26:5745M,95.05208333
{fpoint_intdiv_reg[27],fpoint_fradiv_reg[27]}<=28'h63_e9c71   ;//频点27:5755M,99.91319444
{fpoint_intdiv_reg[28],fpoint_fradiv_reg[28]}<=28'h64_1638e   ;//频点28:5765M,100.0868055
{fpoint_intdiv_reg[29],fpoint_fradiv_reg[29]}<=28'h64_6f1c7   ;//频点29:5785M,100.4340277
{fpoint_intdiv_reg[30],fpoint_fradiv_reg[30]}<=28'h64_9b8e3   ;//频点30:5795M,100.6076388
{fpoint_intdiv_reg[31],fpoint_fradiv_reg[31]}<=28'h64_c8000      ;//频点31:5805M,100.78125
{fpoint_intdiv_reg[32],fpoint_fradiv_reg[32]}<=28'h65_20e38   ;//频点32:5825M,101.1284722
end
2'b01://38.4M
begin
{fpoint_intdiv_reg[0],fpoint_fradiv_reg[0]}<=28'b11001001_0000_0000_0000_0000_0000   ;//频点0:2412M,201
{fpoint_intdiv_reg[1],fpoint_fradiv_reg[1]}<=28'b11001001_0110_1010_1010_1010_0011   ;//频点1:2417M,201.41666
{fpoint_intdiv_reg[2],fpoint_fradiv_reg[2]}<=28'b11001001_1100_0101_0101_0101_0001   ;//频点2:2422M,201.83333
{fpoint_intdiv_reg[3],fpoint_fradiv_reg[3]}<=28'b11001010_0100_0000_0000_0000_0000   ;//频点3:2427M,202.25
{fpoint_intdiv_reg[4],fpoint_fradiv_reg[4]}<=28'b11001010_1010_1010_1010_0110_0100   ;//频点4:2432M,202.6666
{fpoint_intdiv_reg[5],fpoint_fradiv_reg[5]}<=28'b11001011_0001_0101_0101_0101_0001   ;//频点5:2437M,203.0833
{fpoint_intdiv_reg[6],fpoint_fradiv_reg[6]}<=28'b11001011_1000_0000_0000_0000_0000   ;//频点6:2442M,203.5
{fpoint_intdiv_reg[7],fpoint_fradiv_reg[7]}<=28'b11001011_1110_1010_1010_1010_0011   ;//频点7:2447M,203.91666
{fpoint_intdiv_reg[8],fpoint_fradiv_reg[8]}<=28'b11001100_0101_0101_0101_0011_0010   ;//频点8:2452M,204.3333
{fpoint_intdiv_reg[9],fpoint_fradiv_reg[9]}<=28'b11001100_1100_0000_0000_0000_0000   ;//频点9:2457M,204.75
{fpoint_intdiv_reg[10],fpoint_fradiv_reg[10]}<=28'b11001101_0010_1010_1010_1010_0011   ;//频点10:2462M,205.16666
{fpoint_intdiv_reg[11],fpoint_fradiv_reg[11]}<=28'b11001101_1001_0101_0101_0101_0001   ;//频点11:2467M,205.58333
{fpoint_intdiv_reg[12],fpoint_fradiv_reg[12]}<=28'b11001110_0000_0000_0000_0000_0000   ;//频点12:2472M,206
{fpoint_intdiv_reg[13],fpoint_fradiv_reg[13]}<=28'b11001111_0000_0000_0000_0000_0000   ;//频点13:2484M,207
{fpoint_intdiv_reg[14],fpoint_fradiv_reg[14]}<=28'hb3_dc71c   ;//频点14:5180M,179.861111
{fpoint_intdiv_reg[15],fpoint_fradiv_reg[15]}<=28'hb4_35555   ;//频点15:5190M,180.208333
{fpoint_intdiv_reg[16],fpoint_fradiv_reg[16]}<=28'hb4_8e38e   ;//频点16:5200M,180.555555
{fpoint_intdiv_reg[17],fpoint_fradiv_reg[17]}<=28'hb5_40000       ;//频点17:5220M,181.25
{fpoint_intdiv_reg[18],fpoint_fradiv_reg[18]}<=28'hb5_98e38   ;//频点18:5230M,181.597222
{fpoint_intdiv_reg[19],fpoint_fradiv_reg[19]}<=28'hb5_f1c71   ;//频点19:5240M,181.944444
{fpoint_intdiv_reg[20],fpoint_fradiv_reg[20]}<=28'hb6_a38e2   ;//频点20:5260M,182.638888
{fpoint_intdiv_reg[21],fpoint_fradiv_reg[21]}<=28'hb6_fc71c   ;//频点21:5270M,182.986111
{fpoint_intdiv_reg[22],fpoint_fradiv_reg[22]}<=28'hb7_55554   ;//频点22:5280M,183.333333
{fpoint_intdiv_reg[23],fpoint_fradiv_reg[23]}<=28'hb8_071c6   ;//频点23:5300M,184.027777
{fpoint_intdiv_reg[24],fpoint_fradiv_reg[24]}<=28'hb8_60000       ;//频点24:5310M,184.375
{fpoint_intdiv_reg[25],fpoint_fradiv_reg[25]}<=28'hb8_b8e38   ;//频点25:5320M,184.722222
{fpoint_intdiv_reg[26],fpoint_fradiv_reg[26]}<=28'hbe_1aaaa   ;//频点26:5745M,190.1041666
{fpoint_intdiv_reg[27],fpoint_fradiv_reg[27]}<=28'hc7_d38e3   ;//频点27:5755M,199.8263888
{fpoint_intdiv_reg[28],fpoint_fradiv_reg[28]}<=28'hc8_2c71c   ;//频点28:5765M,200.1736111
{fpoint_intdiv_reg[29],fpoint_fradiv_reg[29]}<=28'hc8_de38e   ;//频点29:5785M,200.8680555
{fpoint_intdiv_reg[30],fpoint_fradiv_reg[30]}<=28'hc9_371c7   ;//频点30:5795M,201.2152777
{fpoint_intdiv_reg[31],fpoint_fradiv_reg[31]}<=28'hc9_90000       ;//频点31:5805M,201.5625
{fpoint_intdiv_reg[32],fpoint_fradiv_reg[32]}<=28'hca_41c71   ;//频点32:5825M,202.2569444
end
2'b10://52M
begin
{fpoint_intdiv_reg[0],fpoint_fradiv_reg[0]}<=28'b10010100_0110_1110_0100_0110_1110   ;//频点0:2412M,148.43076923
{fpoint_intdiv_reg[1],fpoint_fradiv_reg[1]}<=28'b10010100_1011_1101_0000_1011_1101   ;//频点1:2417M,148.738461538
{fpoint_intdiv_reg[2],fpoint_fradiv_reg[2]}<=28'h95_0bd0b   ;//频点2:2422M,149.0461538
{fpoint_intdiv_reg[3],fpoint_fradiv_reg[3]}<=28'h95_5a95a   ;//频点3:2427M,149.35384615
{fpoint_intdiv_reg[4],fpoint_fradiv_reg[4]}<=28'h95_a95a9   ;//频点4:2432M,149.66153846
{fpoint_intdiv_reg[5],fpoint_fradiv_reg[5]}<=28'h95_f81f8   ;//频点5:2437M,149.9692307
{fpoint_intdiv_reg[6],fpoint_fradiv_reg[6]}<=28'h96_46e46   ;//频点6:2442M,150.276923
{fpoint_intdiv_reg[7],fpoint_fradiv_reg[7]}<=28'h96_95a95   ;//频点7:2447M,150.5846153
{fpoint_intdiv_reg[8],fpoint_fradiv_reg[8]}<=28'h96_e46e4   ;//频点8:2452M,150.8923076
{fpoint_intdiv_reg[9],fpoint_fradiv_reg[9]}<=28'h97_33333   ;//频点9:2457M,151.2
{fpoint_intdiv_reg[10],fpoint_fradiv_reg[10]}<=28'h97_81f81   ;//频点10:2462M,151.5076923
{fpoint_intdiv_reg[11],fpoint_fradiv_reg[11]}<=28'h97_d0bd0  ;//频点11:2467M,151.8153846
{fpoint_intdiv_reg[12],fpoint_fradiv_reg[12]}<=28'h98_1f81f   ;//频点12:2472M,152.123076923
{fpoint_intdiv_reg[13],fpoint_fradiv_reg[13]}<=28'h98_dc8dc   ;//频点13:2484M,152.86153846
{fpoint_intdiv_reg[14],fpoint_fradiv_reg[14]}<=28'h84_d20d2   ;//频点14:5180M,132.82051282
{fpoint_intdiv_reg[15],fpoint_fradiv_reg[15]}<=28'h85_13b13   ;//频点15:5190M,133.07692307
{fpoint_intdiv_reg[16],fpoint_fradiv_reg[16]}<=28'h85_55555   ;//频点16:5200M,133.33333333
{fpoint_intdiv_reg[17],fpoint_fradiv_reg[17]}<=28'h85_d89d8   ;//频点17:5220M,133.84615384
{fpoint_intdiv_reg[18],fpoint_fradiv_reg[18]}<=28'h86_1a41a   ;//频点18:5230M,134.10256410
{fpoint_intdiv_reg[19],fpoint_fradiv_reg[19]}<=28'h86_5be5b   ;//频点19:5240M,134.35897435
{fpoint_intdiv_reg[20],fpoint_fradiv_reg[20]}<=28'h86_df2df   ;//频点20:5260M,134.87179487
{fpoint_intdiv_reg[21],fpoint_fradiv_reg[21]}<=28'h87_20d20   ;//频点21:5270M,135.12820512
{fpoint_intdiv_reg[22],fpoint_fradiv_reg[22]}<=28'h87_62762   ;//频点22:5280M,135.38461538
{fpoint_intdiv_reg[23],fpoint_fradiv_reg[23]}<=28'h87_e5be5   ;//频点23:5300M,135.89743589
{fpoint_intdiv_reg[24],fpoint_fradiv_reg[24]}<=28'h88_27627   ;//频点24:5310M,136.15384615
{fpoint_intdiv_reg[25],fpoint_fradiv_reg[25]}<=28'h88_69069   ;//频点25:5320M,136.41025641
{fpoint_intdiv_reg[26],fpoint_fradiv_reg[26]}<=28'h93_4ec4e   ;//频点26:5745M,147.30769230
{fpoint_intdiv_reg[27],fpoint_fradiv_reg[27]}<=28'h93_90690   ;//频点27:5755M,147.56410256
{fpoint_intdiv_reg[28],fpoint_fradiv_reg[28]}<=28'h93_d20d2   ;//频点28:5765M,147.82051282
{fpoint_intdiv_reg[29],fpoint_fradiv_reg[29]}<=28'h94_55555   ;//频点29:5785M,148.33333333
{fpoint_intdiv_reg[30],fpoint_fradiv_reg[30]}<=28'h94_96f96   ;//频点30:5795M,148.58974358
{fpoint_intdiv_reg[31],fpoint_fradiv_reg[31]}<=28'h94_d89d8   ;//频点31:5805M,148.84615384
{fpoint_intdiv_reg[32],fpoint_fradiv_reg[32]}<=28'h95_5be5b   ;//频点32:5825M,149.35897435
end
default://不应该存在此状态
begin
{fpoint_intdiv_reg[0],fpoint_fradiv_reg[0]}<=28'h64_00000   ;
{fpoint_intdiv_reg[1],fpoint_fradiv_reg[1]}<=28'h64_00000   ;
{fpoint_intdiv_reg[2],fpoint_fradiv_reg[2]}<=28'h64_00000   ;
{fpoint_intdiv_reg[3],fpoint_fradiv_reg[3]}<=28'h64_00000   ;
{fpoint_intdiv_reg[4],fpoint_fradiv_reg[4]}<=28'h64_00000   ;
{fpoint_intdiv_reg[5],fpoint_fradiv_reg[5]}<=28'h64_00000   ;
{fpoint_intdiv_reg[6],fpoint_fradiv_reg[6]}<=28'h64_00000   ;
{fpoint_intdiv_reg[7],fpoint_fradiv_reg[7]}<=28'h64_00000   ;
{fpoint_intdiv_reg[8],fpoint_fradiv_reg[8]}<=28'h64_00000   ;
{fpoint_intdiv_reg[9],fpoint_fradiv_reg[9]}<=28'h64_00000   ;
{fpoint_intdiv_reg[10],fpoint_fradiv_reg[10]}<=28'h64_00000   ;
{fpoint_intdiv_reg[11],fpoint_fradiv_reg[11]}<=28'h64_00000   ;
{fpoint_intdiv_reg[12],fpoint_fradiv_reg[12]}<=28'h64_00000   ;
{fpoint_intdiv_reg[13],fpoint_fradiv_reg[13]}<=28'h64_00000   ;
{fpoint_intdiv_reg[14],fpoint_fradiv_reg[14]}<=28'h64_00000   ;
{fpoint_intdiv_reg[15],fpoint_fradiv_reg[15]}<=28'h64_00000   ;
{fpoint_intdiv_reg[16],fpoint_fradiv_reg[16]}<=28'h64_00000   ;
{fpoint_intdiv_reg[17],fpoint_fradiv_reg[17]}<=28'h64_00000       ;
{fpoint_intdiv_reg[18],fpoint_fradiv_reg[18]}<=28'h64_00000   ;
{fpoint_intdiv_reg[19],fpoint_fradiv_reg[19]}<=28'h64_00000   ;
{fpoint_intdiv_reg[20],fpoint_fradiv_reg[20]}<=28'h64_00000   ;
{fpoint_intdiv_reg[21],fpoint_fradiv_reg[21]}<=28'h64_00000   ;
{fpoint_intdiv_reg[22],fpoint_fradiv_reg[22]}<=28'h64_00000   ;
{fpoint_intdiv_reg[23],fpoint_fradiv_reg[23]}<=28'h64_00000   ;
{fpoint_intdiv_reg[24],fpoint_fradiv_reg[24]}<=28'h64_00000       ;
{fpoint_intdiv_reg[25],fpoint_fradiv_reg[25]}<=28'h64_00000   ;
{fpoint_intdiv_reg[26],fpoint_fradiv_reg[26]}<=28'h64_00000   ;
{fpoint_intdiv_reg[27],fpoint_fradiv_reg[27]}<=28'h64_00000   ;
{fpoint_intdiv_reg[28],fpoint_fradiv_reg[28]}<=28'h64_00000  ;
{fpoint_intdiv_reg[29],fpoint_fradiv_reg[29]}<=28'h64_00000   ;
{fpoint_intdiv_reg[30],fpoint_fradiv_reg[30]}<=28'h64_00000   ;
{fpoint_intdiv_reg[31],fpoint_fradiv_reg[31]}<=28'h64_00000     ;
{fpoint_intdiv_reg[32],fpoint_fradiv_reg[32]}<=28'h64_00000   ;
end
endcase
end

assign PLL_PLLREADY=PLL_PLLREADY_reg;//单次频点搜索完成的指示信号
assign PLL_AFC_FBEXP=PLL_AFC_FBEXP_reg;
assign PLL_ERROR_AFC=PLL_ERROR_AFC_reg;
assign DIV=(manual_reg||ref_error_reg)		?	DIV_manual	:
		finish_reg		?	fpoint_intdiv_reg[point]	:
		fpoint_intdiv_reg[cycle_count_reg];//表示整数部分
assign MASH=(manual||ref_error)?MASH_manual:finish_reg?fpoint_fradiv_reg[point]:fpoint_fradiv_reg[cycle_count_reg];//表示小数部分
assign Fbw=(manual||ref_error)?Fbw_manual:finish_reg?point_fbw_reg[point]:Fbw_reg;//给VCO的频带控制字
assign finish=finish_reg;//频点全部搜索完成的指示信号
assign State[3:0]=AFC_State_cs[3:0];
assign	State[7:4]=4'h0;
assign ref_error=ref_error_reg;//参考频率是否在规划范围内
assign manual=manual_reg;//是否在手动模式，如果参考频率不在规划范围内，会自动跳手动模式

endmodule
