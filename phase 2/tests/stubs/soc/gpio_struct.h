#pragma once
struct Reg {int base;bool high;void operator=(uint32_t mask){for(int i=0;i<32;i++)if(mask&(1UL<<i))pins[base+i]=high;}};
struct Bank {Reg val;};
struct {Reg out_w1ts{0,true},out_w1tc{0,false};Bank out1_w1ts{{32,true}},out1_w1tc{{32,false}};} GPIO;
