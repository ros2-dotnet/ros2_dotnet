/* Copyright 2023 Queensland University of Technology.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;
using System.Linq;
using System.Runtime.InteropServices;
using rcl_interfaces.msg;
using rcl_interfaces.srv;
using ROS2.ParameterHandling;

namespace ROS2
{
    internal class ParameterHandler
    {
        private readonly Node _node;
        // ParameterRecord is immutable, so the stored records can be passed to
        // callers and callbacks without copying.
        private readonly IDictionary<string, ParameterRecord> _parameters = new Dictionary<string, ParameterRecord>();
        private readonly IDictionary<string, ParameterDescriptor> _descriptors = new Dictionary<string, ParameterDescriptor>();

        private readonly Publisher<ParameterEvent> _publisherEvent;

        private Action<IReadOnlyList<ParameterRecord>> _postSetParametersCallbacks;

        internal ParameterHandler(Node node)
        {
            _node = node;
            _publisherEvent = node.CreatePublisher<ParameterEvent>("/parameter_events", QosProfile.ParameterEventsProfile);

            // TODO: (sh) Use QosProfile.ParametersProfile for the services like
            // rclcpp and rclpy, once CreateService accepts a QoS profile.
            node.CreateService<DescribeParameters, DescribeParameters_Request, DescribeParameters_Response>("~/describe_parameters", OnDescribeParametersServiceRequest);
            node.CreateService<GetParameterTypes, GetParameterTypes_Request, GetParameterTypes_Response>("~/get_parameter_types", OnGetParameterTypesServiceRequest);
            node.CreateService<GetParameters, GetParameters_Request, GetParameters_Response>("~/get_parameters", OnGetParametersServiceRequest);
            node.CreateService<ListParameters, ListParameters_Request, ListParameters_Response>("~/list_parameters", OnListParametersServiceRequest);
            node.CreateService<SetParameters, SetParameters_Request, SetParameters_Response>("~/set_parameters", OnSetParametersServiceRequest);
            node.CreateService<SetParametersAtomically, SetParametersAtomically_Request, SetParametersAtomically_Response>("~/set_parameters_atomically", OnSetParametersAtomicallyServiceRequest);
        }

        #region Service Request Handlers

        private void OnDescribeParametersServiceRequest(DescribeParameters_Request request, DescribeParameters_Response response)
        {
            foreach (string name in request.Names)
            {
                if (_descriptors.TryGetValue(name, out ParameterDescriptor descriptor))
                {
                    response.Descriptors.Add(descriptor);
                }
                else
                {
                    // return an empty list if one parameter is not declared.
                    response.Descriptors.Clear();
                    return;
                }
            }
        }

        private void OnGetParameterTypesServiceRequest(GetParameterTypes_Request request, GetParameterTypes_Response response)
        {
            foreach (string name in request.Names)
            {
                if (_parameters.TryGetValue(name, out ParameterRecord parameter))
                {
                    response.Types.Add((byte)parameter.Kind);
                }
                else
                {
                    // return an empty list if one parameter is not declared.
                    response.Types.Clear();
                    return;
                }
            }
        }

        private void OnGetParametersServiceRequest(GetParameters_Request request, GetParameters_Response response)
        {
            foreach (string parameterName in request.Names)
            {
                if (_parameters.TryGetValue(parameterName, out ParameterRecord parameter))
                {
                    response.Values.Add(parameter.ToMessage().Value);
                }
                else
                {
                    // return an empty list if one parameter is not declared.
                    response.Values.Clear();
                    return;
                }
            }
        }

        private void OnListParametersServiceRequest(ListParameters_Request request, ListParameters_Response response)
        {
            try
            {
                if (request.Depth >= 0 && request.Depth <= int.MaxValue)
                {
                    response.Result = ListParameters(request.Prefixes, (int)request.Depth);
                }
                else
                {
                    // return an empty list if the depth is too large.
                }
            }
            catch (Exception)
            {
                response.Result.Names.Clear();
                response.Result.Prefixes.Clear();
            }
        }

        private void OnSetParametersServiceRequest(SetParameters_Request request, SetParameters_Response response)
        {
            foreach (Parameter source in request.Parameters)
            {
                SetParametersResult result = SetParametersAtomicallyFromService(new List<Parameter> { source });
                response.Results.Add(result);
            }
        }

        private void OnSetParametersAtomicallyServiceRequest(SetParametersAtomically_Request request, SetParametersAtomically_Response response)
        {
            response.Result = SetParametersAtomicallyFromService(request.Parameters);
        }

        private SetParametersResult SetParametersAtomicallyFromService(List<Parameter> parameters)
        {
            List<ParameterRecord> records;
            try
            {
                records = parameters.Select(ParameterRecord.CreateFromMessage).ToList();
                ApplyParametersAtomically(records);
            }
            catch (Exception ex)
            {
                return new SetParametersResult
                {
                    Successful = false,
                    Reason = ex.Message
                };
            }

            try
            {
                InvokePostSetParametersCallbacks(records);
            }
            catch (Exception)
            {
                // TODO: (sh) Add logging. The parameters are already set at
                // this point, so don't report a failure to the caller.
            }

            return new SetParametersResult { Successful = true };
        }

        #endregion

        public IDisposable AddPostSetParametersCallback(Action<IReadOnlyList<ParameterRecord>> callback)
        {
            var disposable = new PostSetParametersDisposable(this, callback);
            _postSetParametersCallbacks += callback;
            return disposable;
        }

        internal void RemovePostSetParametersCallback(Action<IReadOnlyList<ParameterRecord>> callback)
        {
            _postSetParametersCallbacks -= callback;
        }

        private ParameterEvent GenerateParameterEventMessage()
        {
            return new ParameterEvent
            {
                Node = _node.FullyQualifiedName,
                Stamp = _node.Clock.Now()
            };
        }

        private void PublishParametersDeclaredEvent(IEnumerable<ParameterRecord> parameters)
        {
            ParameterEvent parameterEvent = GenerateParameterEventMessage();
            parameterEvent.NewParameters.AddRange(parameters.Select(parameter => parameter.ToMessage()));
            _publisherEvent.Publish(parameterEvent);
        }

        private void PublishParametersChangedEvent(IEnumerable<ParameterRecord> parameters)
        {
            ParameterEvent parameterEvent = GenerateParameterEventMessage();
            parameterEvent.ChangedParameters.AddRange(parameters.Select(parameter => parameter.ToMessage()));
            _publisherEvent.Publish(parameterEvent);
        }

        private void PublishParametersDeletedEvent(IEnumerable<ParameterRecord> parameters)
        {
            ParameterEvent parameterEvent = GenerateParameterEventMessage();
            parameterEvent.DeletedParameters.AddRange(parameters.Select(parameter => parameter.ToMessage()));
            _publisherEvent.Publish(parameterEvent);
        }

        private bool TryGetParameterOverride(string name, byte typeCode, out ParameterRecord parameterOverride)
        {
            parameterOverride = null;
            if (!RCLdotnet.HasGlobalParameterOverrides) return false;

            ParameterValue overrideValue = new ParameterValue { Type = typeCode };
            ParameterDelegates.LookupResult lookupResult;

            using (SafeHandle messageHandle = MessageStaticMemberCache<ParameterValue>.CreateMessageHandle())
            {
                RCLdotnet.WriteToMessageHandle(overrideValue, messageHandle);
                lookupResult = (ParameterDelegates.LookupResult)ParameterDelegates.native_rcl_try_get_parameter(messageHandle, RCLdotnet.GlobalParameterOverrideHandle, _node.Handle, name);
                if (lookupResult == ParameterDelegates.LookupResult.Found)
                {
                    // Only read from the message handle if the parameter is
                    // overridden, as the value is not valid otherwise.
                    RCLdotnet.ReadFromMessageHandle(overrideValue, messageHandle);
                }
            }

            switch (lookupResult)
            {
                case ParameterDelegates.LookupResult.Found:
                    parameterOverride = ParameterRecord.CreateFromMessage(new Parameter { Name = name, Value = overrideValue });
                    return true;
                case ParameterDelegates.LookupResult.TypeMismatch:
                    throw new InvalidParameterTypeException(name, $"The override for parameter \"{name}\" doesn't match the declared type {(ParameterKind)typeCode}!");
                default:
                    return false;
            }
        }

        private ParameterRecord DeclareParameter(string name, ParameterKind kind, Func<ParameterRecord> createDefaultValue, ParameterDescriptor descriptor = null)
        {
            // rclcpp and rclpy reject empty names as well. The other naming
            // rules (allowed characters, separators) are not validated yet.
            if (name == null) throw new ArgumentNullException(nameof(name));
            if (name.Length == 0) throw new ArgumentException("The parameter name must not be empty.", nameof(name));

            byte typeCode = (byte)kind;

            if (descriptor == null)
            {
                descriptor = new ParameterDescriptor
                {
                    Name = name,
                    Type = typeCode
                };
            }
            else
            {
                // Copy the descriptor to avoid mutation of the internal storage via mutable object.
                descriptor = RCLdotnet.DeepCopyMessage(descriptor);

                // Override the name and type in the provided descriptor.
                // rclpy and rclcpp do this in here:
                // - https://github.com/ros2/rclpy/blob/4e8b071127228d5dace5aebf61d02260ecb91253/rclpy/rclpy/node.py#L1303
                // - https://github.com/ros2/rclcpp/blob/a0a2a067d84fd6a38ab4f71b691d51ca5aa97ba5/rclcpp/src/rclcpp/node_interfaces/node_parameters.cpp#L460
                // - https://github.com/ros2/rclcpp/blob/a0a2a067d84fd6a38ab4f71b691d51ca5aa97ba5/rclcpp/src/rclcpp/node_interfaces/node_parameters.cpp#L287-L289
                descriptor.Name = name;
                descriptor.Type = typeCode;
            }

            // This check doesn't happen atomically, but so is it in rclcpp and
            // rclpy as far as I can see as well. Maybe check if this should be
            // changed (upstream as well).
            if (_parameters.ContainsKey(name))
            {
                throw new ParameterAlreadyDeclaredException(name);
            }

            if (!TryGetParameterOverride(name, typeCode, out ParameterRecord declaredParameter))
            {
                // ParameterRecord copies array values on creation, so the
                // caller can't mutate the stored value.
                declaredParameter = createDefaultValue();
            }

            _parameters.Add(name, declaredParameter);
            _descriptors.Add(name, descriptor);

            var declaredParameters = new List<ParameterRecord> { declaredParameter }.AsReadOnly();
            PublishParametersDeclaredEvent(declaredParameters);
            InvokePostSetParametersCallbacks(declaredParameters);

            return declaredParameter;
        }

        public ParameterRecord DeclareParameter(string name, bool defaultValue, ParameterDescriptor descriptor = null)
        {
            return DeclareParameter(name, ParameterKind.Bool, () => ParameterRecord.Create(name, defaultValue), descriptor);
        }

        public ParameterRecord DeclareParameter(string name, long defaultValue, ParameterDescriptor descriptor = null)
        {
            return DeclareParameter(name, ParameterKind.Integer, () => ParameterRecord.Create(name, defaultValue), descriptor);
        }

        public ParameterRecord DeclareParameter(string name, double defaultValue, ParameterDescriptor descriptor = null)
        {
            return DeclareParameter(name, ParameterKind.Double, () => ParameterRecord.Create(name, defaultValue), descriptor);
        }

        public ParameterRecord DeclareParameter(string name, string defaultValue, ParameterDescriptor descriptor = null)
        {
            if (defaultValue == null) throw new ArgumentNullException(nameof(defaultValue));

            return DeclareParameter(name, ParameterKind.String, () => ParameterRecord.Create(name, defaultValue), descriptor);
        }

        public ParameterRecord DeclareParameter(string name, IEnumerable<byte> defaultValue, ParameterDescriptor descriptor = null)
        {
            if (defaultValue == null) throw new ArgumentNullException(nameof(defaultValue));

            return DeclareParameter(name, ParameterKind.ByteArray, () => ParameterRecord.Create(name, defaultValue), descriptor);
        }

        public ParameterRecord DeclareParameter(string name, IEnumerable<bool> defaultValue, ParameterDescriptor descriptor = null)
        {
            if (defaultValue == null) throw new ArgumentNullException(nameof(defaultValue));

            return DeclareParameter(name, ParameterKind.BoolArray, () => ParameterRecord.Create(name, defaultValue), descriptor);
        }

        public ParameterRecord DeclareParameter(string name, IEnumerable<long> defaultValue, ParameterDescriptor descriptor = null)
        {
            if (defaultValue == null) throw new ArgumentNullException(nameof(defaultValue));

            return DeclareParameter(name, ParameterKind.IntegerArray, () => ParameterRecord.Create(name, defaultValue), descriptor);
        }

        public ParameterRecord DeclareParameter(string name, IEnumerable<double> defaultValue, ParameterDescriptor descriptor = null)
        {
            if (defaultValue == null) throw new ArgumentNullException(nameof(defaultValue));

            return DeclareParameter(name, ParameterKind.DoubleArray, () => ParameterRecord.Create(name, defaultValue), descriptor);
        }

        public ParameterRecord DeclareParameter(string name, IEnumerable<string> defaultValue, ParameterDescriptor descriptor = null)
        {
            if (defaultValue == null) throw new ArgumentNullException(nameof(defaultValue));

            return DeclareParameter(name, ParameterKind.StringArray, () => ParameterRecord.Create(name, defaultValue), descriptor);
        }

        public void UndeclareParameter(string name)
        {
            if (!_descriptors.TryGetValue(name, out ParameterDescriptor descriptor))
            {
                throw new ParameterNotDeclaredException(name);
            }

            if (descriptor.ReadOnly) throw new ParameterImmutableException(name);

            ParameterRecord parameter = _parameters[name];

            _parameters.Remove(name);
            _descriptors.Remove(name);

            // rclcpp and rclpy don't publish an event when undeclaring a
            // parameter. Publish it anyway, as this is what the
            // deleted_parameters field is meant for, and it keeps tools
            // listening to /parameter_events in sync.
            PublishParametersDeletedEvent(new List<ParameterRecord> { parameter });
        }

        public ParameterRecord GetParameter(string name)
        {
            if (_parameters.TryGetValue(name, out ParameterRecord parameter))
            {
                return parameter;
            }

            throw new ParameterNotDeclaredException(name);
        }

        public IReadOnlyList<ParameterRecord> GetParameters(IEnumerable<string> names)
        {
            if (names == null) throw new ArgumentNullException(nameof(names));

            List<ParameterRecord> results = new List<ParameterRecord>();

            foreach (string parameterName in names)
            {
                if (_parameters.TryGetValue(parameterName, out ParameterRecord parameter))
                {
                    results.Add(parameter);
                }
                else
                {
                    throw new ParameterNotDeclaredException(parameterName);
                }
            }

            return results;
        }

        public void SetParameter(ParameterRecord parameter)
        {
            if (parameter == null) throw new ArgumentNullException(nameof(parameter));

            SetParametersAtomically(new List<ParameterRecord> { parameter });
        }

        public void SetParameters(IEnumerable<ParameterRecord> parameters)
        {
            if (parameters == null) throw new ArgumentNullException(nameof(parameters));

            // Check all arguments before setting any parameter.
            List<ParameterRecord> parameterList = parameters.ToList();
            if (parameterList.Contains(null)) throw new ArgumentException("The parameters must not contain null.", nameof(parameters));

            // Each parameter is set on its own, a failing one doesn't prevent
            // the others from being set. Collect the failures and report them
            // together at the end.
            List<Exception> exceptions = null;

            foreach (ParameterRecord source in parameterList)
            {
                try
                {
                    SetParametersAtomically(new List<ParameterRecord> { source });
                }
                catch (Exception ex)
                {
                    if (exceptions == null) exceptions = new List<Exception>();
                    exceptions.Add(ex);
                }
            }

            if (exceptions != null)
            {
                throw new AggregateException("Not all parameters could be set, see the inner exceptions for details.", exceptions);
            }
        }

        public void SetParametersAtomically(IEnumerable<ParameterRecord> parameters)
        {
            if (parameters == null) throw new ArgumentNullException(nameof(parameters));

            // Copy the list, as the caller could modify it after this call.
            // The records themselves are immutable.
            List<ParameterRecord> parameterList = parameters.ToList();
            if (parameterList.Contains(null)) throw new ArgumentException("The parameters must not contain null.", nameof(parameters));

            SetParametersAtomically(parameterList);
        }

        private void ValidateParameter(ParameterRecord update)
        {
            ParameterDescriptor descriptor = _descriptors[update.Name];

            if (descriptor.ReadOnly)
            {
                throw new ParameterImmutableException(update.Name, $"Parameter \"{update.Name}\" cannot be set because it is read-only!");
            }

            if (update.Kind == ParameterKind.NotSet)
            {
                // rclcpp (Foxy) undeclares parameters set to NOT_SET. Since
                // Galactic this is only allowed for dynamically typed
                // parameters, which are not supported yet.
                throw new InvalidParameterTypeException(update.Name, $"Cannot undeclare statically typed parameter \"{update.Name}\" by setting it to NOT_SET!");
            }

            if ((byte)update.Kind != descriptor.Type)
            {
                throw new InvalidParameterTypeException(update.Name, $"Wrong parameter type, parameter \"{update.Name}\" is of type {(ParameterKind)descriptor.Type}, setting it to {update.Kind} is not allowed!");
            }

            // TODO: Check value compatibility against ParameterDescriptor constraints.
        }

        private void SetParametersAtomically(List<ParameterRecord> parameters)
        {
            ApplyParametersAtomically(parameters);
            InvokePostSetParametersCallbacks(parameters);
        }

        private void ApplyParametersAtomically(List<ParameterRecord> parameters)
        {
            // Nothing to do, avoid publishing an empty event.
            if (parameters.Count == 0) return;

            // Undeclared parameters are a usage error, like in GetParameter(s).
            // Check them first, so the exception doesn't depend on the order
            // of the parameters.
            foreach (ParameterRecord source in parameters)
            {
                if (!_descriptors.ContainsKey(source.Name))
                {
                    throw new ParameterNotDeclaredException(source.Name);
                }
            }

            foreach (ParameterRecord source in parameters)
            {
                ValidateParameter(source);
            }

            foreach (ParameterRecord source in parameters)
            {
                _parameters[source.Name] = source;
            }

            PublishParametersChangedEvent(parameters);
        }

        private void InvokePostSetParametersCallbacks(IList<ParameterRecord> parameters)
        {
            if (parameters.Count == 0) return;

            // Copy into local variable to avoid races when another thread deregisters the last callback.
            var postSetParametersCallbacks = _postSetParametersCallbacks;
            if (postSetParametersCallbacks == null) return;

            // The records are immutable, only wrap the list so the callbacks
            // can't modify it.
            var readOnlyParameters = parameters as ReadOnlyCollection<ParameterRecord> ?? new ReadOnlyCollection<ParameterRecord>(parameters);
            postSetParametersCallbacks.Invoke(readOnlyParameters);
        }

        public bool HasParameter(string name) => _parameters.ContainsKey(name);

        public ListParametersResult ListParameters(IEnumerable<string> prefixes, int depth)
        {
            if (prefixes == null) throw new ArgumentNullException(nameof(prefixes));

            List<string> prefixList = prefixes.ToList();

            if (depth < 0)
            {
                throw new ArgumentOutOfRangeException(nameof(depth), "Depth must be greater than or equal to 0.");
            }

            const char Separator = '.';
            bool SeparatorsLessThanDepth(string str) => str.Count(c => c == Separator) < depth;

            bool recursive = (prefixList.Count == 0) && (ulong)depth == ListParameters_Request.DEPTH_RECURSIVE;

            var result = new ListParametersResult();
            foreach (var kv in _parameters)
            {
                if (!recursive)
                {
                    bool getAll = (prefixList.Count == 0) && SeparatorsLessThanDepth(kv.Key);
                    if (!getAll)
                    {
                        bool prefixMatches = prefixList.Any(prefix =>
                        {
                            if (kv.Key == prefix)
                            {
                                return true;
                            }

                            if (kv.Key.StartsWith(prefix + Separator))
                            {
                                if ((ulong)depth == ListParameters_Request.DEPTH_RECURSIVE)
                                {
                                    return true;
                                }

                                var substr = kv.Key.Substring(prefix.Length + 1);
                                return SeparatorsLessThanDepth(substr);
                            }

                            return false;
                        });

                        if (!prefixMatches)
                        {
                            continue;
                        }
                    }
                }

                result.Names.Add(kv.Key);
                var lastSeparator = kv.Key.LastIndexOf(Separator);
                if (lastSeparator != -1)
                {
                    var prefix = kv.Key.Substring(0, lastSeparator);
                    if (!result.Prefixes.Contains(prefix))
                    {
                        result.Prefixes.Add(prefix);
                    }
                }
            }

            return result;
        }

        private class PostSetParametersDisposable : IDisposable
        {
            private readonly Action<IReadOnlyList<ParameterRecord>> _callback;
            private readonly ParameterHandler _handler;

            public PostSetParametersDisposable(ParameterHandler handler, Action<IReadOnlyList<ParameterRecord>> callback)
            {
                _handler = handler;
                _callback = callback;
            }

            public void Dispose()
            {
                _handler.RemovePostSetParametersCallback(_callback);
            }
        }
    }
}
