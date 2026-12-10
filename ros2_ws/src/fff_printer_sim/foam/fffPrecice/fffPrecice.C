/*---------------------------------------------------------------------------*\
fffPrecice: the "Fluid" preCICE participant of the strand case
(foam/strip.py coupled:=true; the other participant is the ROS 2 cfd_bridge node).

Each time window it reads from the printer
    FlowRate          melt flow out of the nozzle, whole strand [m^3/s]
    PrintSpeed        nozzle speed = bed velocity in the nozzle frame [m/s]
    MeltTemperature   polymer entering the nozzle bore [K]
and writes the strand at x = probeX behind the nozzle axis
    StrandTemperature polymer-weighted mean temperature [K] (0 before it arrives)
    StrandArea        cross-section, whole strand [m^2]

The case is half the strand (symmetry plane y = 0). The official preCICE
OpenFOAM adapter does not support OpenFOAM.org 12 yet, hence this one.
Serial runs only. Time steps land on the window ends through timeToNextAction,
which OpenFOAM applies with writeControl adjustableRunTime.

functions
{
    precice { type fffPrecice; libs ("/path/libfffPrecice.so");
              config "/abs/precice-config.xml"; probeX 4.5e-3; }
}
\*---------------------------------------------------------------------------*/

#include "fvMeshFunctionObject.H"
#include "volFields.H"
#include "addToRunTimeSelectionTable.H"
#include <precice/precice.hpp>

namespace Foam
{
namespace functionObjects
{

class fffPrecice
:
    public fvMeshFunctionObject
{
    precice::Participant participant_;
    const label inlet_, bed_;
    precice::VertexID id_[1];
    labelList probe_;           // cells of the column nearest probeX
    scalar probeDx_;            // column width
    bool started_ = false;

    scalar receive(const char* name) const
    {
        double v[1];
        participant_.readData
        (
            "Fluid-Mesh", name, id_, participant_.getMaxTimeStepSize(), v
        );
        return v[0];
    }

    void send(const char* name, const scalar value)
    {
        const double v[1] = {value};
        participant_.writeData("Fluid-Mesh", name, id_, v);
    }

    void applyCommands()
    {
        const scalar q = receive("FlowRate");
        const fvPatch& in = mesh_.boundary()[inlet_];
        volVectorField::Boundary& U =
            mesh_.lookupObjectRef<volVectorField>("U").boundaryFieldRef();
        U[inlet_] == -in.nf()*(q/2)/gSum(in.magSf());
        U[bed_] == vector(receive("PrintSpeed"), 0, 0);
        mesh_.lookupObjectRef<volScalarField>("T").boundaryFieldRef()[inlet_]
            == receive("MeltTemperature");
    }

public:

    TypeName("fffPrecice");

    fffPrecice(const word& name, const Time& runTime, const dictionary& dict)
    :
        fvMeshFunctionObject(name, runTime, dict),
        participant_("Fluid", std::string(dict.lookup<fileName>("config")), 0, 1),
        inlet_(mesh_.boundaryMesh().findIndex("inlet")),
        bed_(mesh_.boundaryMesh().findIndex("bed"))
    {
        if
        (
            Pstream::parRun() || inlet_ < 0 || bed_ < 0
         || runTime.controlDict().lookup<word>("writeControl") != "adjustableRunTime"
        )
        {
            FatalErrorInFunction
                << "needs a serial run of the strip.py case (patches inlet and bed, "
                << "writeControl adjustableRunTime)" << exit(FatalError);
        }
        const scalar x = dict.lookup<scalar>("probeX");
        const vectorField& C = mesh_.cellCentres();
        scalar d = great;
        forAll(C, i)
        {
            d = min(d, mag(C[i].x() - x));
        }
        DynamicList<label> cells;
        scalar v = 0;
        forAll(C, i)
        {
            if (mag(C[i].x() - x) < d + 1e-9)
            {
                cells.append(i);
                v += mesh_.cellVolumes()[i];
            }
        }
        probe_.transfer(cells);
        const vector span = mesh_.bounds().span();
        probeDx_ = v/(span.y()*span.z());
        const double xyz[3] = {x, 0, 0};
        participant_.setMeshVertices("Fluid-Mesh", xyz, id_);
    }

    virtual wordList fields() const
    {
        return wordList::null();
    }

    virtual bool execute()
    {
        if (!started_)
        {
            participant_.initialize();  // second participant: brings window 1's commands
            started_ = true;
        }
        else
        {
            const volScalarField& alpha =
                mesh_.lookupObject<volScalarField>("alpha.polymer");
            const volScalarField& T = mesh_.lookupObject<volScalarField>("T");
            scalar a = 0, aT = 0;
            for (const label c : probe_)
            {
                const scalar w = alpha[c]*mesh_.cellVolumes()[c];
                a += w;
                aT += w*T[c];
            }
            send("StrandTemperature", a > 0 ? aT/a : 0);
            send("StrandArea", 2*a/probeDx_);
            participant_.advance(time_.deltaTValue());
        }
        if (participant_.isCouplingOngoing())
        {
            applyCommands();
        }
        return true;
    }

    virtual scalar timeToNextAction()
    {
        return started_ && participant_.isCouplingOngoing()
            ? participant_.getMaxTimeStepSize() : vGreat;
    }

    virtual bool write()
    {
        return true;
    }

    virtual bool end()
    {
        if (started_)
        {
            participant_.finalize();
        }
        return true;
    }
};

defineTypeNameAndDebug(fffPrecice, 0);
addToRunTimeSelectionTable(functionObject, fffPrecice, dictionary);

} // End namespace functionObjects
} // End namespace Foam
