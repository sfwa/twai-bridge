#ifndef TWAI_FREESTANDING_ASSERT_H
#define TWAI_FREESTANDING_ASSERT_H

#ifndef assert
#define assert(expr) ((void)0)
#endif

#ifndef static_assert
#define static_assert _Static_assert
#endif

#endif
