// Path sensitization constraints for KF-ATPG (Assignment 4).
//
// These are the two functions I wrote for the UCSB KF-ATPG framework:
// AtpgObj::BuildFromPath_NR (non-robust) and AtpgObj::BuildFromPath_R (robust).
// They were in kai_objective.cpp. The framework itself is not in this repository
// (see README.md), so this file does not compile on its own. It uses these
// framework types and helpers: PATH, KaiGATE, TRANSITION (R/F), AtpgObj::cleanup(),
// AtpgObj::AddObj(name, value) and ToCUTName(gate, time_frame), which returns the
// name of the gate's copy in time frame 0 or 1 of the expanded circuit.

void AtpgObj::BuildFromPath_NR(PATH *pptr)
{
	cleanup();
	KaiGATE *CurG, *PreG;
	TRANSITION CurT, PreT;
	assert(pptr->NoGate() == pptr->NoTrans());

	PreG = pptr->GetGate(0);  /* input gate on sensitive path*/
	PreT = pptr->GetTrans(0); /* input transition on sensitive path*/

	if (PreT == R || PreT == F)
	{
		AddObj(ToCUTName(PreG, 0), PreT == R ? 0 : 1);
		AddObj(ToCUTName(PreG, 1), PreT == R ? 1 : 0);
	}
	else
	{
		cerr << "R/F Error !" << endl;
		exit(-1);
	}

	/*Fault Propagation = off-input setting on sensitive path */
	for (int i = 0; i < pptr->NoGate(); ++i)
	{
		CurG = pptr->GetGate(i);
		CurT = pptr->GetTrans(i);

		const bool isAndFamily = (CurG->GetFunction() == G_AND ||
								  CurG->GetFunction() == G_NAND);
		const int NCV = isAndFamily ? 1 : 0; // AND/NAND→1, OR/NOR→0

		if (CurG->GetFunction() == G_PI)
		{
			if (CurT == R || CurT == F)
			{
				AddObj(ToCUTName(CurG, 0), CurT == R ? 0 : 1);
				AddObj(ToCUTName(CurG, 1), CurT == R ? 1 : 0);
			}
			else
			{
				cerr << "R/F Error !" << endl;
				exit(-1);
			}
		}
		else if (PreT == R || PreT == F)
		{
			for (int j = 0; j < CurG->NoFanin(); ++j)
			{
				if (CurG->Fanin(j) != PreG)
				{
					AddObj(ToCUTName(CurG->Fanin(j), 1), NCV);
				}
			}
		}
		else
		{
			cerr << "R/F Error !" << endl;
			exit(-1);
		}

		PreG = CurG;
		PreT = CurT;
	}
}


void AtpgObj::BuildFromPath_R(PATH *pptr) {
	cleanup();
	KaiGATE *CurG, *PreG;
	TRANSITION CurT, PreT;
	assert(pptr->NoGate() == pptr->NoTrans());

	for (int i = 0; i < pptr->NoGate(); ++i) {
		CurG = pptr->GetGate(i);
		CurT = pptr->GetTrans(i);

		const bool isAndFamily = (CurG->GetFunction() == G_AND ||
								  CurG->GetFunction() == G_NAND);
		const int NCV = isAndFamily ? 1 : 0; // AND/NAND →1, OR/NOR →0

		if (CurG->GetFunction() == G_PI) {
			/* Path node is a primary input */
			if (CurT == R || CurT == F) {
				AddObj(ToCUTName(CurG, 0), CurT == R ? 0 : 1);
				AddObj(ToCUTName(CurG, 1), CurT == R ? 1 : 0);
			}
			else {
				cerr << "R/F Error !" << endl;
				exit(-1);
			}
		}
		else if (PreT == R){
			for (int j = 0; j < CurG->NoFanin(); ++j) {
				if (CurG->Fanin(j) != PreG) {
					AddObj(ToCUTName(CurG->Fanin(j), 1), NCV);
					if(!isAndFamily){
						AddObj(ToCUTName(CurG->Fanin(j), 0), NCV);
					}
				}
			}
		}
		else if (PreT == F){
			for (int j = 0; j < CurG->NoFanin(); ++j) {
				if (CurG->Fanin(j) != PreG) {
					AddObj(ToCUTName(CurG->Fanin(j), 1), NCV);
					if(isAndFamily){
						AddObj(ToCUTName(CurG->Fanin(j), 0), NCV);
					}
				}
			}
		}
		else {
			cerr << "R/F Error !" << endl;
			exit(-1);
		}

		PreG = CurG;
		PreT = CurT;
	}
}
