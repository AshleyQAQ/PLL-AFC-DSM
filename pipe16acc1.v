module pipe16acc1(accreset,accclk,k,temp,cout,jilter);//first acc 
parameter width=20;
input [width-1:0]k;//累加器输入
input accreset;
input accclk;
input jilter;

output reg[width-1:0]temp;//累加结果
output reg cout;//累加器进位结果
reg regc1,regc2,regc3,regc4;
reg  [11:0]   rand_num;//LFSR位数
wire c1,c2,c3,c4,c5;//中间运算进位结果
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
   if (jilter) 
    begin 
	
		 temp<={sum[width-1:2],sum[1]^rand_num[0],sum[0]};
		 //temp<=sum+{{{width-1}{1'b0}},rand_num[0]};
		 regc1<=c1;
         regc2<=c2;
         regc3<=c3;
         regc4<=c4;
         cout<=c5;  
    end 
   else  
	begin
   temp<=sum;
   regc1<=c1;
   regc2<=c2;
   regc3<=c3;
   regc4<=c4;
   cout<=c5;
    end
   end  
end

always@(posedge accclk or negedge accreset)
begin
    if(!accreset)
		rand_num   <=12'b1111_1111_1111;//种子值，切勿设置全零态
    else
        begin
            rand_num[1] <= rand_num[0];
			rand_num[2] <= rand_num[1];
			rand_num[3] <= rand_num[2];
			rand_num[4] <= rand_num[3];
			rand_num[5] <= rand_num[4];
			rand_num[6] <= rand_num[5]^rand_num[11];
			rand_num[7] <= rand_num[6];
			rand_num[8] <= rand_num[7];
			rand_num[9] <= rand_num[8];
			rand_num[10] <= rand_num[9];
			rand_num[11] <= rand_num[10];
			rand_num[0] <= rand_num[11];
			
        end
            
end

assign {c1,sum[3:0]}=k[3:0]+temp[3:0];
assign {c2,sum[7:4]}=k[7:4]+temp[7:4]+regc1;
assign {c3,sum[11:8]}=k[11:8]+temp[11:8]+regc2;
assign {c4,sum[15:12]}=k[15:12]+temp[15:12]+regc3;
assign {c5,sum[19:16]}=k[19:16]+temp[19:16]+regc4;
endmodule

