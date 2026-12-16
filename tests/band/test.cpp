#include "StreamRows.h"
#include <cassert>
#include <cstdio>
#include <initializer_list>
int main() {
  StreamEpoch state;
  state.set(true, 255);
  assert(state && state.tag(state.snapshot()) == 255);
  auto prev = state.snapshot();
  state.set(false); state.set(true, 255);
  assert(state.snapshot() != prev);
  state.set(true); assert(!state.tag(state.snapshot()));
  assert(cdp::startTag("START2 1",8,true,23,3)==1);
  assert(cdp::startTag("START2 255",10,true,26,6)==255);
  assert(!cdp::startTag("START2 1",8,true,25,6));
  assert(!cdp::startTag("START2 1",8,false,500,3));
  for (auto bad : {"START2", "START2 0", "START2 -1", "START2 256", "START2 1x", "START2  2", "START 2"})
    assert(!cdp::startTag(bad,strlen(bad),true,500,3));
  StreamRows<3,13> queue;
  uint16_t v[]={1,2,3};
  for(int i=0;i<259;++i) queue.push(v,3,100+i*2000);
  assert(queue.dropped==256);
  auto reject=[](uint8_t*,unsigned){return false;};
  assert(queue.send(500,3,reject,0,0,44,1)==Tx::Rejected && queue.size()==3);
  assert(queue.send(23,3,[](uint8_t *b,unsigned len){return len==17 && b[0]==1 && b[1]==44 && b[2]==0 && b[6]==100 && b[10]==2 && b[16]==3;},0,0,44,1)==Tx::Accepted);
  queue.push(v,3,518100);
  assert(queue.send(500,3,[](uint8_t *b,unsigned n){return n==23 && b[2]==1;},0,0,44,1)==Tx::Accepted);
  assert(queue.send(23,3,[](uint8_t *b,unsigned n){return n==17 && b[2]==3 && b[3]==1;},0,0,44,1)==Tx::Accepted);
  FifoClock fifo;
  auto a=fifo.first(50000,5,10000);
  auto b=fifo.first(100000,6,10000);
  assert(b>a+40000);
  fifo.reset(); a=fifo.first(0xfffffff0,5,10000);
  b=fifo.first(49984,6,10000);
  assert(int32_t(b-(a+40000))>0);
  puts("PASS");
}
