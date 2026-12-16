/* ********************************************************************
    Plugin "FirgelliLAC" for itom software
    URL: http://www.uni-stuttgart.de/ito
    Copyright (C) 2018, Institut für Technische Optik (ITO),
    Universität Stuttgart, Germany

    This file is part of a plugin for the measurement software itom.

    This itom-plugin is free software; you can redistribute it and/or modify it
    under the terms of the GNU Library General Public Licence as published by
    the Free Software Foundation; either version 2 of the Licence, or (at
    your option) any later version.

    itom and its plugins are distributed in the hope that it will be useful, but
    WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU Library
    General Public Licence for more details.

    You should have received a copy of the GNU Library General Public License
    along with itom. If not, see <http://www.gnu.org/licenses/>.
*********************************************************************** */

#ifndef FIRGELLILAC_H
#define FIRGELLILAC_H

#include "common/addInInterface.h"

#include "dialogFirgelliLAC.h"
#include "dockWidgetFirgelliLAC.h"

#include <qsharedpointer.h>
#include <qvector.h>
#include <qpair.h>
#include <qbytearray.h>
#include <qlibrary.h>

#ifdef _WIN32
    // Windows: Microchip MPUSBAPI (mpusbapi.dll)
    #define NOMINMAX
    #include <Windows.h>
#else
    // macOS / Linux: libusb
    #include <cstdint>
    #include "libusb.h"
    typedef uint8_t BYTE;
#endif

#if defined(_WIN64)
    typedef unsigned __int64 ulong_t;
    typedef __int64 long_t;
#else
    typedef unsigned long long ulong_t;
    typedef long long long_t;
#endif

//----------------------------------------------------------------------------------------------------------------------------------
/** @class FirgelliLACInterface
*/
class FirgelliLACInterface : public ito::AddInInterfaceBase
{
    Q_OBJECT
    Q_PLUGIN_METADATA(IID "ito.AddInInterfaceBase" )
    Q_INTERFACES(ito::AddInInterfaceBase)
    PLUGIN_ITOM_API

    protected:

    public:
        FirgelliLACInterface();
        ~FirgelliLACInterface() {};
        ito::RetVal getAddInInst(ito::AddInBase **addInInst);

    private:
        ito::RetVal closeThisInst(ito::AddInBase **addInInst);

        ito::RetVal loadDLL();
        ito::RetVal unloadDLL();

        QLibrary mLib;

    signals:

    public slots:
};

//----------------------------------------------------------------------------------------------------------------------------------
/** @class FirgelliLAC
*/
class FirgelliLAC : public ito::AddInActuator
{
    Q_OBJECT

    protected:
        FirgelliLAC();
        ~FirgelliLAC() {}

    public:
        friend class FirgelliLACInterface;

        const ito::RetVal showConfDialog(void);    /*!<shows the configuration dialog*/
        int hasConfDialog(void) { return 1; } //!< indicates that this plugin has got a configuration dialog

    private:
        ito::AddInDataIO *m_pSer;

#ifdef _WIN32
        HANDLE LACOutpipe;
        HANDLE LACInpipe;
#else
        libusb_context *m_usbContext;
        libusb_device_handle *m_usbHandle;
        unsigned char m_usbEndpointOut; //!< address of the OUT endpoint 1 (0x01)
        unsigned char m_usbEndpointIn;  //!< address of the IN endpoint 1 (0x81)
        int m_usbTransferType;          //!< LIBUSB_TRANSFER_TYPE_BULK or LIBUSB_TRANSFER_TYPE_INTERRUPT

        ito::RetVal usbOpen(int &deviceNum);
        ito::RetVal usbTransfer(unsigned char endpoint, BYTE *data, int length);
        void usbClose();
#endif
        int m_async;
        double m_pos;  // actually position in mm
        int m_targetSteps;  // only for waitForDone

        QSharedPointer<ito::Param> endlineParam;

        ito::RetVal LACWrite(const BYTE command, const int value, const bool checkAnswer = false);
        ito::RetVal LACRead(BYTE &retCommand, int &retAnswer);
        ito::RetVal LACSetPos(const double posMM, bool relNotAbs, ItomSharedSemaphore *waitCond = NULL);    /*!< Set a position (absolute or relative) */
        ito::RetVal LACCheckStatus();
        ito::RetVal LACCheckError(ito::RetVal retval);

        ito::RetVal waitForDone(const int timeoutMS = -1, const QVector<int> axis = QVector<int>() /*if empty -> all axis*/, const int flags = 0 /*for your use*/);

    public slots:
        ito::RetVal getParam(QSharedPointer<ito::Param> val, ItomSharedSemaphore *waitCond = NULL);
        ito::RetVal setParam(QSharedPointer<ito::ParamBase> val, ItomSharedSemaphore *waitCond = NULL);

        ito::RetVal init(QVector<ito::ParamBase> *paramsMand, QVector<ito::ParamBase> *paramsOpt, ItomSharedSemaphore *waitCond = NULL);
        ito::RetVal close(ItomSharedSemaphore *waitCond);

        //! Starts calibration for a single axis
        ito::RetVal calib(const int axis, ItomSharedSemaphore *waitCond = NULL);
        //! Starts calibration for all axis -> calls single axis version
        ito::RetVal calib(const QVector<int> axis, ItomSharedSemaphore *waitCond = NULL);
        //! Not implelemted yet
        ito::RetVal setOrigin(const int axis, ItomSharedSemaphore *waitCond = NULL);
        //! Not implelemted yet
        ito::RetVal setOrigin(const QVector<int> axis, ItomSharedSemaphore *waitCond = NULL);
        //! Reads out status request answer and gives back ito::retOk or ito::retError
        ito::RetVal getStatus(QSharedPointer<QVector<int> > status, ItomSharedSemaphore *waitCond);
        //! Get the position of a single axis
        ito::RetVal getPos(const int axis, QSharedPointer<double> pos, ItomSharedSemaphore *waitCond);
        //! Get the position of a all axis -> calls single axis version
        ito::RetVal getPos(const QVector<int> axis, QSharedPointer<QVector<double> > pos, ItomSharedSemaphore *waitCond);
        //! Set an absolute position and go there. Waits if m_async=0. Calls SMCSetPos of axis=0 else ito::retError
        ito::RetVal setPosAbs(const int axis, const double pos, ItomSharedSemaphore *waitCond = NULL);
        //! Set an absolute position and go there. Waits if m_async=0. Calls SMCSetPos of axis[0]=0 && axis.size()=1 else ito::retError
        ito::RetVal setPosAbs(const QVector<int> axis, QVector<double> pos, ItomSharedSemaphore *waitCond = NULL);
        //! Set a relative offset of current position and go there. Waits if m_async=0. Calls SMCSetPos of axis=0 else ito::retError
        ito::RetVal setPosRel(const int axis, const double pos, ItomSharedSemaphore *waitCond = NULL);
        //! Set a relative offset of current position and go there. Waits if m_async=0. Calls SMCSetPos of axis[0]=0 && axis.size()=1 else ito::retError
        ito::RetVal setPosRel(const QVector<int> axis, QVector<double> pos, ItomSharedSemaphore *waitCond = NULL);

        //! Emits status and position if triggered. Used form the dockingwidget
        ito::RetVal requestStatusAndPosition(bool sendCurrentPos, bool sendTargetPos);

    private slots:
        void dockWidgetVisibilityChanged( bool visible );
};

//----------------------------------------------------------------------------------------------------------------------------------

#endif // FirgelliLAC_H
