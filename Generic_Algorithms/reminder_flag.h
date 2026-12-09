#ifndef REMINDER_FLAG_H_
#define REMINDER_FLAG_H_

class reminder_flag
{
public:
  reminder_flag( void)
  : status( false)
  {}
  void set( void)
  {
    status = true;
  }
  bool test_and_reset( void)
  {
    // Only clear a flag that was seen set: an unconditional write would
    // lose a set() that happens between the read and the clear.
    if( ! status)
      return false;
    status = false;
    return true;
  }

private:
  volatile bool status;
};

#endif /* REMINDER_FLAG_H_ */
