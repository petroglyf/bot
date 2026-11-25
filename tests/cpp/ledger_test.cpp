// C++ round-trip test for the ledger. Build and run from the repo root:
//
//   cargo build
//   c++ -std=c++20 -Iinclude tests/cpp/ledger_test.cpp target/debug/libbot.a \
//       -o target/ledger_test && ./target/ledger_test

#include <cstdio>
#include <cstdlib>

#include "ledger.hpp"

#define CHECK(cond)                                                  \
  do {                                                               \
    if (!(cond)) {                                                   \
      std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
      std::exit(1);                                                  \
    }                                                                \
  } while (0)

using ledger::EntryHeader;
using ledger::JointFrame;
using ledger::Target;

int main() {
  // Layouts agree with Rust for every registered schema.
  CHECK(ledger::check_layouts());

  EntryHeader* entry = ledger::new_entry<Target>();
  CHECK(entry != nullptr);

  {
    ledger::Writer<Target> writer(entry);
    CHECK(writer.claimed());
    CHECK(!ledger::Writer<Target>(entry).claimed());  // single writer

    // C++ writes in place into the back buffer.
    Target& back = writer.begin();
    back = Target{1.0, 2.0, 3.0};
    writer.commit();

    {
      // A reader pins the front for the duration of a "function call".
      ledger::ReadGuard<Target> view(entry);
      CHECK(view->x == 1.0 && view->y == 2.0 && view->z == 3.0);

      // Commits while pinned do not disturb the reader; latest wins.
      writer.write(Target{4.0, 4.0, 4.0});
      writer.write(Target{5.0, 5.0, 5.0});
      CHECK(view->x == 1.0);
    }  // last reader leaves: the pending commit is published here

    ledger::ReadGuard<Target> after(entry);
    CHECK(after->x == 5.0);
  }

  ledger::free_entry(entry);

  // A larger fixed-array schema works the same way.
  EntryHeader* frames = ledger::new_entry<JointFrame>();
  {
    ledger::Writer<JointFrame> writer(frames);
    JointFrame& f = writer.begin();
    for (int i = 0; i < 32; ++i) f.rpos[i] = i * 0.5;
    f.count = 32;
    writer.commit();
  }
  {
    ledger::ReadGuard<JointFrame> view(frames);
    CHECK(view->count == 32 && view->rpos[31] == 15.5);
  }
  ledger::free_entry(frames);

  std::puts("ledger C++ test: OK");
  return 0;
}
