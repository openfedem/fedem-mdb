// SPDX-FileCopyrightText: 2023 SAP SE
//
// SPDX-License-Identifier: Apache-2.0
//
// This file is part of FEDEM - https://openfedem.org
////////////////////////////////////////////////////////////////////////////////

/*!
  \file FmModelExpOptions.H
  \brief Class holding model export options.
*/

#ifndef FM_MODEL_EXP_OPTIONS_H
#define FM_MODEL_EXP_OPTIONS_H

#include "vpmDB/FmModelMemberBase.H"


/*!
  \brief Class holding model export options.
*/

class FmModelExpOptions : public FmModelMemberBase
{
  //! \cond DO_NOT_DOCUMENT
  Fmd_DB_HEADER_INIT();
  //! \endcond

public:
  //! \brief Default constructor.
  FmModelExpOptions();

  // From FmBase
  virtual std::ostream& writeFMF(std::ostream& os = std::cout);
  virtual bool clone(FmBase* obj, int depth);
  virtual const char* getUITypeName() const { return "ModelExportOptions"; }

  //! \brief Creates a new options object by reading fata from a stream.
  static bool readAndConnect(std::istream& is, std::ostream& os = std::cout);

protected:
  //! \brief The destructor disconnects the object from the model database.
  virtual ~FmModelExpOptions();

  // From FmBase
  virtual bool cloneLocal(FmBase* obj, int depth);

public:
  // Options for streaming app export
  FFaField<std::string> streamFilename;
  FFaField<std::string> streamInputIndGroup;
  FFaField<std::string> streamOutputIndGroup;
  FFaField<double>      streamWindowSize;
  FFaField<bool>        streamTransferState;
  FFaField<bool>        streamAppExport;

  // Options for batch app export
  FFaField<std::string> batchFilename;
  FFaField<std::string> batchInputIndGroup;
  FFaField<bool>        batchSurfaceOnly;
  FFaField<bool>        batchStressRecovery;
  FFaField<bool>        batchAllFEParts;
  FFaField<bool>        batchAppExport;

  // Options for FMU-export
  FFaField<std::string> fmuFilename;      //!< Name of the exported FMU
  FFaField<std::string> fmiVersion;       //!< Which FMI standard to use
  FFaField<bool>        inclExtFuncFile;  //!< Include external function file?
  FFaField<bool>        inclSolverBinary; //!< Include the solver binaries?
  FFaField<bool>        fmuExport;        //!< On/off toggle for FMU export
};

#endif
