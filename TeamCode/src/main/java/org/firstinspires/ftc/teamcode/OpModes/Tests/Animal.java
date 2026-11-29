package org.firstinspires.ftc.teamcode.OpModes.Tests;

import org.firstinspires.ftc.teamcode.Core.Hardware.HighModule;

public class Animal {

    protected int nrPicioare, nrOchi, varsta;
    protected boolean areCoada, areAripi, areCioc;


    public Animal(int nrOchi, int nrPicioare, int varsta, boolean areAripi, boolean areCioc, boolean areCoada){
        this.nrOchi = nrOchi;
        this.nrPicioare = nrPicioare;
        this.varsta = varsta;
        this.areAripi = areAripi;
        this.areCioc = areCioc;
        this.areCoada = areCoada;
    }

    public void setVarsta(int varsta){
        this.varsta = varsta;
    }

    public int getVarsta(){
        return varsta;
    }

}
