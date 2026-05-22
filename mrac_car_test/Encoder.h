#include <Arduino.h>

class Encoder
{
private:
    int CLK, DT;
    float wheelDiameter;
    int PPR;

    static volatile long count;
    static volatile int lastCLK;
    static int clkPin;
    static int dtPin;

    long lastCount = 0;
    unsigned long lastTime = 0;

public:

    Encoder(int clk, int dt, float dia, int ppr)
    {
        CLK = clk;
        DT = dt;
        wheelDiameter = dia;
        PPR = ppr;
    }

    static void isr()
    {
        int currentCLK = digitalRead(clkPin);

        if(currentCLK != lastCLK)
        {
            if(digitalRead(dtPin) != currentCLK)
                count++;
            else
                count--;
        }

        lastCLK = currentCLK;
    }

    void begin()
    {
        clkPin = CLK;
        dtPin  = DT;

        pinMode(CLK, INPUT_PULLUP);
        pinMode(DT, INPUT_PULLUP);

        lastCLK = digitalRead(CLK);

        attachInterrupt(digitalPinToInterrupt(CLK), isr, CHANGE);

        lastTime = millis();
    }

    long getCount()
    {
        noInterrupts();
        long c = count;
        interrupts();
        return c;
    }

    float getDistance()
    {
        float circumference = 3.1416 * wheelDiameter;
        return getCount() * circumference / PPR;
    }

    float getSpeed()
    {
        unsigned long now = millis();
        float dt = (now - lastTime) / 1000.0;

        if(dt <= 0) return 0;

        long c = getCount();
        long delta = c - lastCount;

        float circumference = 3.1416 * wheelDiameter;
        float dist = delta * circumference / PPR;

        lastCount = c;
        lastTime = now;

        return dist / dt;
    }

    void reset()
    {
        noInterrupts();
        count = 0;
        interrupts();

        lastCount = 0;
        lastTime = millis();
    }
};

volatile long Encoder::count = 0;
volatile int Encoder::lastCLK = LOW;
int Encoder::clkPin = 0;
int Encoder::dtPin = 0;