#include "sound.h"

#include "globals.h"
#include "display.h"

// Gives feedback when the user changes a selection or confirms a choice.
void bip()
{
    // A buzzer tone can be enabled here if audible feedback is needed.
    // buzzer.playNote(NOTE_A(4),20,15);

    delay(40);
}

// Shows a three-second countdown before the selected movement starts.
void countdown()
{
    printoled("3","");

    // The corresponding countdown tone is currently disabled.
    //buzzer.playNote(NOTE_C(5),200,15);

    delay(500);

    printoled("2","");

    //buzzer.playNote(NOTE_D(5),200,15);

    delay(500);

    printoled("1","");

    //buzzer.playNote(NOTE_E(5),200,15);

    delay(500);

    printoled("GO","");

    //buzzer.playNote(NOTE_G(5),600,15);

    delay(300);
}