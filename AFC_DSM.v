module AFC_DSM (div_int,rst,mash_clk,mash_in,mash_div_out,out_p,out_s,jilter,ref_freq,AFC_RESETB,AFC_START,PLL_AFC_EN_first,PLL_FREF,VCMP,
DIV,Fbw,MASH,PLL_AFC_FBEXP,PLL_ERROR_AFC,PLL_PLLREADY,State,finish,point,ref_error,manual,DIV_manual,MASH_manual,Fbw_manual);

input [7:0] div_int;  //
input mash_clk;
input rst;
input [19:0]mash_in;//小数分频比
input jilter;          //抖动开关，是否在第一级efm上加上抖动
output [7:0]mash_div_out;
output [4:0]out_p;
output [2:0]out_s;
wire [7:0]mash_div_out;
wire [4:0]out_p;
wire [2:0]out_s;

input AFC_RESETB;
input AFC_START;
input PLL_AFC_EN_first;
input PLL_FREF;
input [5:0]point;//频点个数
input [1:0]ref_freq;//参考频率类别,00:76.8,01:38.4,10:52,11:error
input [7:0]DIV_manual;//manual后缀为手动输入，在手动模式和参考频率不在规划范围内时使用
input [19:0]MASH_manual;
input [7:0]Fbw_manual;
input [1:0] VCMP;                                               
output [7:0]  DIV;
output [7:0]  Fbw;
output [19:0]  MASH;
output [1:0]  PLL_AFC_FBEXP;
output PLL_ERROR_AFC;
output PLL_PLLREADY;
output [7:0]  State;
output finish;
output ref_error;
output manual;

wire [5:0]point;
wire AFC_RESETB;
wire AFC_START;
wire PLL_AFC_EN_first;
wire PLL_FREF;
wire [1:0]ref_freq;
wire [1:0] VCMP;                                             
wire [7:0] DIV;
wire [7:0] Fbw;
wire [19:0] MASH;
wire [1:0] PLL_AFC_FBEXP;
wire PLL_ERROR_AFC;
wire PLL_PLLREADY;
wire [7:0] State;
wire finish;
wire ref_error;
wire manual;
wire  [7:0]DIV_manual;//manual后缀为手动输入，在手动模式和参考频率不在规划范围内时使用
wire [19:0]MASH_manual;
wire [7:0]Fbw_manual;

assign out_p=mash_div_out[7:3];
assign out_s=mash_div_out[2:0];

wire c1,c2,c3;//单级累加器进位输出结果
wire [19:0]temp1,temp2;
wire jilter_temp;

assign jilter_temp=((mash_in!=0)&&jilter)? 1:0;

pipe16acc1 acc1(.accreset(rst),.accclk(mash_clk),.k(mash_in),.temp(temp1),.cout(c1),.jilter(jilter_temp));
pipe16acc2 acc2(.accreset(rst),.accclk(mash_clk),.k(temp1),.temp(temp2),.cout(c2));
pipe16acc3 acc3(.accreset(rst),.accclk(mash_clk),.k(temp2),.cout(c3));
combiner comb(.div_int(div_int),.combreset(rst),.combclk(mash_clk),.c1(c1),.c2(c2),.c3(c3),.combout(mash_div_out));

afc i1 (
// port map - connection between master ports and signals/registers   
	.AFC_RESETB(AFC_RESETB),
	.AFC_START(AFC_START),
	.DIV(DIV),
	.Fbw(Fbw),
	.MASH(MASH),
	.PLL_AFC_EN_first(PLL_AFC_EN_first),
	.PLL_AFC_FBEXP(PLL_AFC_FBEXP),
	.PLL_ERROR_AFC(PLL_ERROR_AFC),
	.PLL_FREF(PLL_FREF),
	.PLL_PLLREADY(PLL_PLLREADY),
	.State(State),
	.VCMP(VCMP),
	.finish(finish),
	.point(point),
	.ref_freq(ref_freq),
	.ref_error(ref_error),
	.manual(manual)
);

endmodule

