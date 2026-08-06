/*
 * mDelay.c - Pure C implementation
 */

#include "mDelay.h"
#include "Interfaces/iPit.h"

//-----------------------------------------------------------------------------
// Delay module setup
//-----------------------------------------------------------------------------
void mDelay_Setup(void)
{
	iPit_InitDelay(kPit1);
	iPit_InitDelay(kPit2);
	iPit_Config(kPit1, kPit1Period);
	iPit_Config(kPit2, kPit2Period);
}

void mDelay_Open(void)
{
	iPit_StartPit(kPit1);
	iPit_StartPit(kPit2);
}

void mDelay_Close(void)
{
}

Int16 mDelay_GetDelay(PitEnum aPit, UInt16 aDelay)
{
	return iPit_GetDelay(aPit, aDelay);
}

void mDelay_DelayRelease(PitEnum aPit, UInt16 aDelayNb)
{
	iPit_DelayRelease(aPit, aDelayNb);
}

void mDelay_ReStart(PitEnum aPit, UInt16 aDelayNb, UInt16 aDelay)
{
	iPit_ReStart(aPit, aDelayNb, aDelay);
}

bool mDelay_IsDelayDone(PitEnum aPit, UInt16 aDelayNb)
{
	return iPit_IsDelayDone(aPit, aDelayNb);
}

void usleep(int useconds)
{
	int i = 0;
	int j = 0;
	for (i = 0; i < useconds; i++)
	{
		j++;
	}
}

// -----------------------------------------------------------------------------
// NEW FUNCTION: Blocking Delay in Milliseconds
// -----------------------------------------------------------------------------
void mDelay_DelayMs(UInt16 aDelay)
{
    Int16 delayNb;

    // Request a timer from PIT1
    delayNb = mDelay_GetDelay(kPit1, aDelay);

    if (delayNb >= 0)
    {
        // Wait until done
        while (!mDelay_IsDelayDone(kPit1, delayNb))
        {
            // Busy wait
        }
        // Release timer
        mDelay_DelayRelease(kPit1, delayNb);
    }
    else
    {
        // Fallback if PIT is busy
        volatile int i;
        unsigned long total = (unsigned long)aDelay * 15000;
        for(i = 0; i < total; i++) {
             __asm("NOP");
        }
    }
}
