#include "../TrackBox_Gen2/TrackBoxGattGuard.h"
#include <cassert>
#include <cstdio>
using namespace tbgatt;
int main(){
  Guard g; Outcome o{};
  auto id=g.begin(FIFO,1,0xF902,100);
  assert(id&&g.busy()); assert(!g.begin(CREDIT,1,1,101));
  assert(g.poll(109,o)==Wait::Pending);
  assert(!g.finish(id+1,1,0));assert(!g.finish(id,2,0));
  assert(g.finish(id,1,0)); assert(!g.finish(id,1,0));
  assert(g.poll(120,o)==Wait::Done&&o.kind==FIFO&&o.code==0xF902&&o.status==0&&!o.late);
  assert(g.poll(121,o)==Wait::Idle);
  // Exact incident: no ACK until NimBLE 30s; no other write, fail closed.
  id=g.begin(FIFO,1,0xF902,54420000);
  assert(g.poll(54424999,o)==Wait::Pending);
  assert(g.poll(54425000,o)==Wait::Soft);assert(g.poll(54426000,o)==Wait::Pending);
  assert(!g.begin(CLOSE,1,0xff,54426000));
  assert(g.finish(id,1,13));assert(g.poll(54450000,o)==Wait::Done&&o.late&&o.status==13);
  // Even late success is not permission to restart polling.
  id=g.begin(CREDIT,1,32,0);assert(g.finish(id,1,0));assert(g.poll(5000,o)==Wait::Done&&o.late);
  // Missing callback forever: bounded alarm, never release slot for another GATT.
  id=g.begin(FIFO,1,0xF912,0);
  assert(g.poll(35000,o)==Wait::Hard&&g.busy());
  assert(g.poll(40000,o)==Wait::Pending);assert(!g.begin(CLOSE,1,0xff,40001));
  g.abandon();auto next=g.begin(CLOSE,2,0xff,41000);assert(next!=id);
  assert(!g.finish(id,1,0));assert(g.finish(next,2,0));assert(g.poll(41001,o)==Wait::Done&&o.kind==CLOSE);
  // Immediate native submit error passes through same completion.
  id=g.begin(FIFO,2,0xF912,0);assert(g.finish(id,2,6));assert(g.poll(0,o)==Wait::Done&&o.status==6);
  // Millis wrap and credit budget (no clamping).
  id=g.begin(FIFO,2,0xF902,0xFFFFFF00u);assert(g.poll(100,o)==Wait::Pending);
  assert(g.finish(id,2,0));assert(g.poll(200,o)==Wait::Done&&!o.late);
  assert(creditWithinBudget(4096)&&!creditWithinBudget(4097)&&!creditWithinBudget(33260)&&!creditWithinBudget(-1));
  puts("PASS: single inflight, wrong/stale callback, immediate error, 30s replay, late ACK, hard stop, wrap, credit guard");
}
