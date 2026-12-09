#ifndef MUTEX_IMPLEMENTATION_H_
#define MUTEX_IMPLEMENTATION_H_
// single-threaded test environment: the lock only counts how deep it is held,
// so tests can check that flash writes happen while the lock is held
inline int & stub_lock_depth( void) { static int depth = 0; return depth; }
struct StubScopedLock
{
  StubScopedLock() { ++stub_lock_depth(); }
  ~StubScopedLock() { --stub_lock_depth(); }
};
#define LOCK_SECTION() StubScopedLock stub_scoped_lock
#endif
