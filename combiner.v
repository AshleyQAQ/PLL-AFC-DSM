module combiner(div_int,combreset,combclk,c1,c2,c3,combout);//error cancel
input[7:0] div_int;
input combclk,c1,c2,c3,combreset;
output [7:0] combout;
reg c11,c12;
reg c21,c22;
reg c31,c32;
reg [7:0] combout;
wire [7:0] temp;
always @(posedge combclk or negedge combreset)
begin
    if (!combreset)
    begin
    c11<=0;c12<=0;
    c21<=0;c22<=0;
    c31<=0;c32<=0;
    combout[7:0]<=8'b01100000;//96
   end
   else
   begin
   c11<=c1;c12<=c11;
   c21<=c2;c22<=c21;
   c31<=c3;c32<=c31;
   combout<=temp;
   end
end

assign temp=c12+c21-c22+c3-c31-c31+c32+div_int;


endmodule
