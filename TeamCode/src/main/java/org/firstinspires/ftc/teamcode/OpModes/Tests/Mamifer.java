package org.firstinspires.ftc.teamcode.OpModes.Tests;

public class Mamifer extends Animal{


    public Mamifer(int nrOchi, int nrPicioare, int varsta, boolean areAripi, boolean areCioc, boolean areCoada) {
        super(nrOchi, nrPicioare, varsta, areAripi, areCioc, areCoada);
    }

    @Override
    public int getVarsta() {
        return varsta;
    }
}
