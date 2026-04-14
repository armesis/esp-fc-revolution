#include <Arduino.h>
#include <Espfc.h>
#include <unistd.h>

int main()
{
  Espfc::Espfc fc;
  fc.load();
  fc.begin();

  while(true)
  {
    fc.update();
    fc.updateOther();
    ::usleep(1000);
  }

  return 0;
}
