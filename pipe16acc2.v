module pipe16acc2(accreset,accclk,k,temp,cout);//second acc
parameter width=20;
input [width-1:0]k;//累加器输入
input accreset;
input accclk;
output [width-1:0]temp;
output cout;
reg [width-1:0]temp;
reg regc1,regc2,regc3,regc4,cout;
wire c1,c2,c3,c4,c5;
wire [width-1:0]sum;
always @(posedge accclk or negedge accreset)
begin
    if(!accreset)
    begin
        regc1<=0;
        regc2<=0;
        regc3<=0;
        regc4<=0;
        cout<=0;
        temp<=0;
    end
    else
    begin
       temp<=sum;		//(1-z^-1)
       regc1<=c1;
       regc2<=c2;
       regc3<=c3;
       regc4<=c4;
       cout<=c5;
   end 
end	
assign {c1,sum[3:0]}=k[3:0]+temp[3:0];
assign {c2,sum[7:4]}=k[7:4]+temp[7:4]+regc1;
assign {c3,sum[11:8]}=k[11:8]+temp[11:8]+regc2;
assign {c4,sum[15:12]}=k[15:12]+temp[15:12]+regc3;
assign {c5,sum[19:16]}=k[19:16]+temp[19:16]+regc4;
endmodule
