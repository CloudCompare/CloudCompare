//##########################################################################
//#                                                                        #
//#                       CLOUDCOMPARE PLUGIN: qM3C2                       #
//#                                                                        #
//#  This program is free software; you can redistribute it and/or modify  #
//#  it under the terms of the GNU General Public License as published by  #
//#  the Free Software Foundation; version 2 or later of the License.      #
//#                                                                        #
//#  This program is distributed in the hope that it will be useful,       #
//#  but WITHOUT ANY WARRANTY; without even the implied warranty of        #
//#  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the          #
//#  GNU General Public License for more details.                          #
//#                                                                        #
//#            COPYRIGHT: UNIVERSITE EUROPEENNE DE BRETAGNE                #
//#                                                                        #
//##########################################################################

#ifndef Q_M3C2_PROCESS_HEADER
#define Q_M3C2_PROCESS_HEADER

//Local
#include "qM3C2Dialog.h"

class ccMainAppInterface;

//! M3C2 process
/** See "Accurate 3D comparison of complex topography with terrestrial laser scanner:
	application to the Rangitikei canyon (N-Z)", Lague, D., Brodu, N. and Leroux, J.,
	2013, ISPRS journal of Photogrammmetry and Remote Sensing
**/
class qM3C2Process
{
public:
	
	//! Computes the M3C2 distances
	/** If the process fails or is canceled by the user, the input clouds are left unchanged
		and nothing is added to the DB (apart from the clouds' octrees).
		\param[in] dlg M3C2 parameters
		\param[out] errorMessage error message (if the method returns false)
		\param[out] outputCloud output cloud (command line mode only, i.e. if app is null)
		\param[in] allowDialogs whether dialogs can be displayed
		\param[in] parentWidget parent widget (for dialogs)
		\param[in] app main application interface (if any)
		\param[out] canceled whether the process has been canceled by the user (optional)
		\return success
	**/
	static bool Compute(const qM3C2Dialog& dlg,
						QString& errorMessage,
						ccPointCloud*& outputCloud,
						bool allowDialogs,
						QWidget* parentWidget = nullptr,
						ccMainAppInterface* app = nullptr,
						bool* canceled = nullptr);

};

#endif //Q_M3C2_PROCESS_HEADER
