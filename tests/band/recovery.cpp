#include "StreamRows.h"
#include <cassert>
#include <cstdio>
#include <initializer_list>
template<unsigned N,unsigned W> void replay(unsigned hz, unsigned channels, unsigned target, unsigned mtu){
 StreamRows<N,W> stream; unsigned sent=0, input=0; bool refused=false;
 for(unsigned ms=0;ms<9000;ms++){
   if(ms%(1000/hz)==0){uint16_t row[6]={uint16_t(input++)}; stream.push(row,channels);}
   if(ms<3000)continue;
   for(int i=0;i<4;i++){
    auto result=stream.send(mtu,target,[&](uint8_t *packet,unsigned len){
      if(!refused){refused=true;return false;}
      for(unsigned j=0;j<len;j+=2*channels+1){assert(packet[j]==uint8_t(sent));assert((packet[j+1]*256u+packet[j+2])==sent);sent++;}return true;
    },ms,hz); if(result!=Tx::Accepted)break;
   }
   if(ms==3000)assert(stream.size()==3*hz+1);
   if(ms==3010)assert(sent<=target+hz/50);
 }
 assert(!stream.dropped && stream.size()<target && sent+stream.size()==input);
 printf("%u Hz %u CH MTU %u: %u in order, %u tail, no loss\n",hz,channels,mtu,sent,stream.size());
}
int main(){for(unsigned mtu:{23,247,500}){replay<signalCapacity,13>(500,3,20,mtu);replay<signalCapacity,13>(500,6,20,mtu);replay<motionCapacity,7>(100,3,5,mtu);}}
